/*
    OpenAstroExplorer with OnStepX
    Copyright (C) 2026 Danny Nguyen
    SPDX-License-Identifier: LGPL-2.1-or-later
*/

#include "lx200_OnStep_OpenAstroExplorer.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace
{
void publish(INDI::PropertyText &property, IPState state, std::initializer_list<std::string> values)
{
    bool changed = state != property.getState();
    size_t index = 0;
    for (const auto &value : values)
    {
        auto &item = property[index++];
        if (value != item.getText())
        {
            item.setText(value.c_str());
            changed = true;
        }
    }
    if (changed)
    {
        property.setState(state);
        property.apply();
    }
}

std::string decimal(double value, const char *unit)
{
    char result[48];
    snprintf(result, sizeof(result), "%.5g %s", value, unit);
    return result;
}

IPState decodeMotor(const std::string &frame, std::string &text)
{
    if (frame == "0")
    {
        text = "Monitoring unavailable";
        return IPS_IDLE;
    }
    // StepDirTmc2209::readStatus substitutes 0xffffffff on a CRC error.
    if (frame == "ST,OA,OB,GA,GB,OT,PW,GF")
    {
        text = "All faults set. Check TMC UART and CRC";
        return IPS_ALERT;
    }
    // Axis.command.cpp emits eight ordered fields, including empty fields.
    static const char *flags[] = {"ST", "OA", "OB", "GA", "GB", "OT", "PW", "GF"};
    static const char *names[] = {"Standstill", "Open A", "Open B", "Short A", "Short B",
                                  "Overtemperature", "Temperature warning", "Driver fault"};
    const bool stopped = frame.rfind("ST,", 0) == 0;
    IPState state = IPS_OK;
    size_t start = 0;
    for (size_t i = 0; i < std::size(flags); ++i)
    {
        const auto end = frame.find(',', start);
        const auto field = frame.substr(start, end - start);
        if ((end == std::string::npos) != (i == std::size(flags) - 1) || (!field.empty() && field != flags[i]))
        {
            text = frame.empty() ? "No reply" : "Invalid status";
            return IPS_ALERT;
        }
        start = end + 1;
        if (field.empty())
            continue;
        if (!text.empty())
            text += ", ";
        text += names[i];
        // TMC2209 open-load flags are unreliable at standstill.
        if (stopped && (i == 1 || i == 2))
            text += " (unconfirmed)";
        else if (i != 0)
            state = IPS_ALERT;
    }
    if (text.empty())
        text = "No flags";
    return state;
}
}

void LX200_OnStep_OpenAstroExplorer::initDiagnostics()
{
    const auto device = getDeviceName();
    health[0].fill("LINK", "Controller", "");
    health[1].fill("CLOCK", "Date and time", "");
    health[2].fill("SITE", "Location", "");
    health[3].fill("REFERENCE", "Position reference", "");
    health[4].fill("NV", "EEPROM startup", "");
    health[5].fill("READINESS", "GoTo / Sync", "");
    health.fill(device, "OAE_MOUNT_HEALTH", "Readiness", "Mount Health", IP_RO, 0, IPS_IDLE);
    mountSettings[0].fill("POLE", "Sync declination limit", "");
    mountSettings[1].fill("RA", "RA Sync limit", "");
    mountSettings[2].fill("DEC", "Dec Sync limit", "");
    mountSettings[3].fill("SPEED", "GoTo speed", "");
    mountSettings.fill(device, "OAE_MOUNT_SETTINGS", "Controller limits", "Mount Health", IP_RO, 0, IPS_IDLE);
    lastRejection[0].fill("COMMAND", "Operation", "");
    lastRejection[1].fill("REASON", "Reason", "");
    lastRejection.fill(device, "OAE_LAST_REJECTION", "Last rejection", "Mount Health", IP_RO, 0, IPS_IDLE);
    refreshDiagnostics[0].fill("REFRESH", "Refresh diagnostics", ISS_OFF);
    refreshDiagnostics.fill(device, "OAE_REFRESH", "Mount and motors", "Mount Health", IP_RW, ISR_ATMOST1, 0, IPS_IDLE);

    static const char *axes[] = {"RA", "DEC", "ALTITUDE", "AZIMUTH"};
    static const char *labels[] = {"RA", "Dec", "Polar altitude (F1)", "Polar azimuth (F2)"};
    for (size_t i = 0; i < std::size(axes); ++i)
    {
        motorLights[i].fill(axes[i], labels[i], IPS_IDLE);
        motorStatus[i].fill(axes[i], labels[i], "");
    }
    motorLights.fill(device, "OAE_MOTOR_HEALTH", "TMC2209 health", "Motor Diagnostics", IPS_IDLE);
    motorStatus.fill(device, "OAE_MOTOR_STATUS", "Driver flags", "Motor Diagnostics", IP_RO, 0, IPS_IDLE);
    flipStatus[0].fill("PIER", "Pier side", "");
    flipStatus[1].fill("STATE", "Flip status", "");
    flipStatus[2].fill("ANGLE", "Mount hour angle", "");
    flipStatus[3].fill("REMAINING", "Time to limit (est.)", "");
    flipStatus.fill(device, "OAE_FLIP_STATUS", "Meridian", "Meridian Flip", IP_RO, 0, IPS_IDLE);
    refraction[0].fill("MODE", "Correction", "");
    refraction[1].fill("TEMPERATURE", "Air temperature", "");
    refraction[2].fill("PRESSURE", "Air pressure", "");
    refraction.fill(device, "OAE_REFRACTION", "OnStepX inputs", "Refraction", IP_RO, 0, IPS_IDLE);
}

void LX200_OnStep_OpenAstroExplorer::resetDiagnostics()
{
    int major = 0, minor = 0;
    sscanf(firmware[2].getText(), "%d.%d", &major, &minor);
    hasNewStatus = major > 10 || (major == 10 && minor >= 29);
    nextDiagnostics = {};
    pausedAtHome = false;
    mountError = isSimulation() ? 0 : -1;
    poleLimit.reset();
    clockReady.reset();
    referenceTrusted.reset();
    stepsPerDegree = 0;
    airValid = true;
    airTemperature.clear();
    airPressure.clear();
    for (auto property : {std::addressof(status), std::addressof(health), std::addressof(mountSettings),
                          std::addressof(lastRejection), std::addressof(motorStatus), std::addressof(flipStatus),
                          std::addressof(refraction)})
    {
        property->setState(IPS_IDLE);
        for (auto &item : *property)
            item.setText("Waiting");
    }
    lastRejection[0].setText("None");
    lastRejection[1].setText("");
    motorLights.setState(IPS_IDLE);
    for (auto &light : motorLights)
        light.setState(IPS_IDLE);
    for (auto property : {std::addressof(autoFlip), std::addressof(flipMode), std::addressof(flipResume),
                          std::addressof(refreshDiagnostics), std::addressof(compensation), std::addressof(trackAxes)})
    {
        property->reset();
        property->setState(IPS_IDLE);
    }
    trackAxes[0].setState(ISS_ON);
    if (isSimulation())
    {
        compensation[1].setState(ISS_ON);
        flipMode[1].setState(ISS_ON);
        autoFlip[0].setState(ISS_ON);
        meridianLimits[0].setValue(15);
        meridianLimits[1].setValue(20);
        meridianLimits.setState(IPS_OK);
    }
}

void LX200_OnStep_OpenAstroExplorer::rejected(const std::string &command, const std::string &reason)
{
    // Omit arguments such as site names and coordinates.
    publish(lastRejection, IPS_ALERT, {command.front() == ':' ? command.substr(0, 3) : command, reason});
    nextDiagnostics = {};
}

void LX200_OnStep_OpenAstroExplorer::readMotors()
{
    static const char *commands[] = {":GXU1#", ":GXU2#", ":GXU4#", ":GXU5#"};
    std::string detail[4];
    IPState overall = IPS_OK;
    bool changed = false;
    for (size_t i = 0; i < std::size(commands); ++i)
    {
        IPState state = IPS_IDLE;
        if (isSimulation())
            detail[i] = "Simulated";
        else if (mountError < 0)
        {
            detail[i] = "Status unavailable";
            state = IPS_ALERT;
        }
        else
            state = decodeMotor(query(commands[i], Reply::Motor), detail[i]);
        if (state == IPS_ALERT || overall == IPS_OK)
            overall = state;
        changed |= motorLights[i].getState() != state;
        motorLights[i].setState(state);
    }
    if (changed || motorLights.getState() != overall)
    {
        motorLights.setState(overall);
        motorLights.apply();
    }
    publish(motorStatus, overall, {detail[0], detail[1], detail[2], detail[3]});
}

void LX200_OnStep_OpenAstroExplorer::readLimits()
{
    double pole = 85, ra = 0, dec = 0, speed = 1;
    const bool limitsOK = isSimulation() || (hasNewStatus &&
        readNumber(":GXEH#", pole) && pole >= 60 && pole <= 90 &&
        readNumber(":GXEI#", ra) && ra >= 0 && ra <= 30 &&
        readNumber(":GXEJ#", dec) && dec >= 0 && dec <= 30);
    const bool speedOK = isSimulation() || (readNumber(":GX97#", speed) && speed > 0);
    poleLimit = limitsOK ? std::optional<double>(pole) : std::nullopt;
    const auto limit = [limitsOK](double value, double disabled) -> std::string
    {
        if (!limitsOK)
            return "Unavailable";
        return value == disabled ? "Off" : decimal(value, "deg");
    };
    publish(mountSettings, !speedOK ? IPS_ALERT : limitsOK ? IPS_OK : hasNewStatus ? IPS_ALERT : IPS_IDLE,
            {limit(pole, 90), limit(ra, 0), limit(dec, 0), speedOK ? decimal(speed, "deg/s") : "Unavailable"});
}

void LX200_OnStep_OpenAstroExplorer::readMeridianLimits()
{
    double east, west;
    const bool ok = readNumber(":GXE9#", east) && readNumber(":GXEA#", west) &&
                    std::abs(east) <= 1440 && std::abs(west) <= 1440;
    const IPState state = ok ? IPS_OK : IPS_ALERT;
    if (meridianLimits.getState() == state && (!ok ||
            (meridianLimits[0].getValue() == east && meridianLimits[1].getValue() == west)))
        return;
    if (ok)
    {
        meridianLimits[0].setValue(east);
        meridianLimits[1].setValue(west);
    }
    meridianLimits.setState(state);
    meridianLimits.apply();
}

void LX200_OnStep_OpenAstroExplorer::updateHealth()
{
    const bool connected = mountError >= 0;
    const bool site = isSimulation() || LocationNP.getState() == IPS_OK;
    const bool failed = ParkSP.getState() == IPS_ALERT;
    const bool blocked = mountError > 0 && mountError != 13;
    const char *reason = !connected ? "No valid mount status" : blocked ? status[3].getText() :
                         failed ? "Check park state" : isParked() ? "Unpark first" :
                         !clockReady ? "Clock unknown" : !*clockReady ? "Set date and time" :
                         !site ? "Check site" : !referenceTrusted ? "Reference unknown" :
                         !*referenceTrusted ? "Position untrusted" : nullptr;
    const bool busy = moving() || polarMoving() || TrackState == SCOPE_PARKING || TrackState == SCOPE_SLEWING ||
                      GuideNSNP.getState() == IPS_BUSY || GuideWENP.getState() == IPS_BUSY;
    const char *nv = !connected || (mountError > 0 && mountError < 13) ? "Unknown" :
                     mountError == 15 ? "Initialization error" : "No error reported";
    publish(health, reason ? IPS_ALERT : busy ? IPS_BUSY : IPS_OK,
            {isSimulation() ? "Simulated" : connected ? "Responding" : "Status unavailable",
             !clockReady ? "Unknown" : *clockReady ? "Ready" : "Waiting for client",
             site ? "Coordinates received" : "Unavailable",
             !referenceTrusted ? "Unknown" : *referenceTrusted ? "Trusted" : "Untrusted",
             nv, reason ? reason : busy ? "Motion in progress" : "Ready for target checks"});
}

void LX200_OnStep_OpenAstroExplorer::updateRefraction()
{
    const int mode = compensation.findOnSwitchIndex();
    std::string description = mountError < 0 || mode < 0 ? "Unknown" : mode == 2 ? "Off" :
                              mode == 1 ? "Refraction" : "Model + refraction";
    if (mountError >= 0 && (mode == 0 || mode == 1))
        description += trackAxes[1].getState() == ISS_ON ? " (RA and Dec)" : " (RA)";
    const bool waiting = airTemperature.empty() || airPressure.empty();
    const bool problem = mountError < 0 || mountError == 13 || !airValid;
    publish(refraction, problem ? IPS_ALERT : waiting || mode == 2 ? IPS_IDLE : IPS_OK,
            {description, waiting ? "Waiting" : airTemperature, waiting ? "Waiting" : airPressure});
}

void LX200_OnStep_OpenAstroExplorer::updateMeridian(bool sample)
{
    const auto pier = mountError < 0 ? PIER_UNKNOWN : getPierSide();
    const bool west = pier == PIER_WEST;
    const char *side = west ? "West" : pier == PIER_EAST ? "East" : "Unknown";
    const bool busy = moving() || polarMoving() || TrackState == SCOPE_SLEWING || TrackState == SCOPE_PARKING;
    const char *state = mountError < 0 ? "Status unavailable" : pausedAtHome ? "Paused at home" :
                        busy ? "Motion in progress" : isParked() ? "Parked" :
                        TrackState != SCOPE_TRACKING ? "Tracking off" : pier == PIER_UNKNOWN ? "No pier side" :
                        !clockReady.value_or(false) || !referenceTrusted.value_or(false) ? "Check mount readiness" :
                        meridianLimits.getState() != IPS_OK ? "Check meridian limits" : nullptr;
    if (state)
    {
        publish(flipStatus, mountError < 0 ? IPS_ALERT : busy || pausedAtHome ? IPS_BUSY : IPS_IDLE,
                {side, state, "-", "-"});
        return;
    }
    if (!sample)
        return;

    // Use the same unwrapped hour angle as Transform::instrumentToMount
    // and Limits::poll. Sky RA includes refraction and pointing corrections.
    double angle, frequency;
    if (isSimulation() || (stepsPerDegree <= 0 && !readNumber(":GXE4#", stepsPerDegree)) ||
            stepsPerDegree <= 0 || !readNumber(":GX42#", angle) || !readNumber(":GXF3#", frequency))
    {
        publish(flipStatus, IPS_ALERT, {side, "Axis data unavailable", "-", "-"});
        return;
    }
    const double ha = west ? angle - 180 : angle;
    const double remaining = west ? meridianLimits[1].getValue() / 4 - ha : ha + meridianLimits[0].getValue() / 4;
    const double speed = (west ? frequency : -frequency) / stepsPerDegree;
    const char *action = autoFlip[1].getState() == ISS_ON ? "OnStepX auto flip on" : "OnStepX auto flip off";
    std::string eta;
    if (remaining <= 0)
        eta = "At or past limit";
    else if (speed <= 0)
        eta = speed < 0 ? "Moving away" : "Stationary";
    else if (remaining / speed > 86400)
        eta = "Over 24 h";
    else
    {
        const long seconds = std::lround(remaining / speed);
        char text[32];
        snprintf(text, sizeof(text), "%02ld:%02ld:%02ld", seconds / 3600, seconds / 60 % 60, seconds % 60);
        eta = text;
    }
    publish(flipStatus, remaining <= 0 ? IPS_ALERT : IPS_OK, {side, action, decimal(ha, "deg"), eta});
}

void LX200_OnStep_OpenAstroExplorer::pollDiagnostics()
{
    const bool active = moving() || polarMoving() || GuideNSNP.getState() == IPS_BUSY || GuideWENP.getState() == IPS_BUSY;
    const bool sample = mountError >= 0 && !active && Clock::now() >= nextDiagnostics;
    if (mountError < 0)
    {
        clockReady.reset();
        referenceTrusted.reset();
        poleLimit.reset();
        nextDiagnostics = {};
        readMotors();
        publish(mountSettings, IPS_ALERT, {"Unavailable", "Unavailable", "Unavailable", "Unavailable"});
    }
    else if (sample)
    {
        clockReady.reset();
        referenceTrusted.reset();
        if (isSimulation())
        {
            clockReady = referenceTrusted = true;
            publish(status, IPS_OK, {"Simulated", TrackState == SCOPE_TRACKING ? "Tracking" : "Idle",
                                    isParked() ? "Parked" : "Unparked", "None"});
        }
        else
        {
            diagnosticDeadline = Clock::now() + std::chrono::seconds(1);
            const auto ready = query(":GX89#", Reply::Byte);
            if (ready == "0" || ready == "1")
                clockReady = ready == "0";
            // Both 10.28q and 10.29g encode coordinate trust in byte 1.
            const auto packed = query(":Gu#");
            if (packed.size() == 9 && std::all_of(packed.begin(), packed.end(), [](unsigned char c) { return c >= 128; })
                    && (packed[3] & 15) == 1)
                referenceTrusted = (packed[1] & 0x10) != 0;
            readMeridianLimits();
        }
        readLimits();
        readMotors();
        nextDiagnostics = Clock::now() + std::chrono::seconds(5);
    }
    updateHealth();
    updateRefraction();
    updateMeridian(sample);
    diagnosticDeadline.reset();
}
