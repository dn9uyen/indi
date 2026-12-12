/*
    OpenAstroExplorer with OnStepX
    Copyright (C) 2003-2026 Jasem Mutlaq (mutlaqja@ikarustech.com)
    Copyright (C) 2026 Danny Nguyen

    SPDX-License-Identifier: LGPL-2.1-or-later
*/

#include "lx200_OnStep_OpenAstroExplorer.h"

#include "indicom.h"
#include <libnova/julian_day.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <termios.h>

extern std::mutex lx200CommsLock;

namespace
{
const char *slewFailureReason(char code)
{
    static const char *errors[] = {"Below horizon", "Above overhead limit", "Controller in standby",
        "Parked", "GoTo in progress", "Outside limits", "Motor fault", "Already moving",
        "Unspecified error. Check clock and position reference"};
    return code >= '1' && code <= '9' ? errors[code - '1'] : "Invalid controller reply";
}

std::string commandFailure(const std::string &code)
{
    if (code.size() != 2 || code.find_first_not_of("0123456789") != std::string::npos)
        return "No valid command error reply";
    const int value = (code[0] - '0') * 10 + code[1] - '0';
    // CommandErrors.h uses 15..23 for the nine :MS# errors.
    if (value >= 15 && value <= 23)
        return slewFailureReason('1' + value - 15);
    static const char *errors[] = {"Request refused", "Request refused", "Unknown command", "Unknown reply",
        "Parameter out of range", "Parameter format", "Alignment failed", "Alignment inactive",
        "Park or home required", "Parked", "Park failed", "Not parked", "No park position",
        "GoTo failed", "Library full"};
    return value < 15 ? errors[value] : "Controller error " + code;
}

// Round the whole coordinate before splitting it so 59.9999 seconds carries
// correctly and negative values between -1 and 0 retain their sign.
std::string sexagesimal(double value, bool hours, bool longitude = false)
{
    int total = std::lround(std::abs(value) * 3600000);
    if (hours)
        total %= 24 * 3600000;
    char text[24];
    snprintf(text, sizeof(text), "%s%0*d%c%02d:%02d.%03d",
             hours ? "" : (value < 0 ? "-" : "+"), longitude ? 3 : 2,
             total / 3600000, hours ? ':' : '*', total / 60000 % 60, total / 1000 % 60, total % 1000);
    return text;
}

bool parseCoordinate(const std::string &text, bool hours, double &value, bool longitude = false)
{
    int degrees, minutes, end = 0;
    double seconds;
    const char *start = text.c_str();
    if (!hours)
    {
        if (*start != '+' && *start != '-')
            return false;
        ++start;
    }
    if (sscanf(start, hours ? "%2d:%2d:%lf%n" : "%3d*%2d:%lf%n", &degrees, &minutes, &seconds, &end) != 3 ||
            start[end] != '\0' || degrees < 0 || minutes < 0 || minutes >= 60 ||
            !std::isfinite(seconds) || seconds < 0 || seconds >= 60)
        return false;

    double angle = degrees + minutes / 60.0 + seconds / 3600.0;
    if (angle > (hours ? 24 : longitude ? 180 : 90))
        return false;
    value = text[0] == '-' ? -angle : angle;
    return true;
}
}

bool LX200_OnStep_OpenAstroExplorer::exchange(const std::string &command, Reply format, std::string &response)
{
    if (isSimulation() || PortFD < 0)
        return false;
    // Bound the extra telemetry sweep on a slow or disconnected serial bridge.
    // Keep the normal command timeout for motion and primary status requests.
    if (diagnosticDeadline && Clock::now() >= *diagnosticDeadline)
        return false;
    const long seconds = diagnosticDeadline ? 0 : 2;
    const long micros = diagnosticDeadline ? 400000 : 0;

    std::lock_guard<std::mutex> lock(lx200CommsLock);
    LOGF_DEBUG("-> %s", command.c_str());
    int count = 0;
    int rc = tty_write_string(PortFD, command.c_str(), &count);
    if (rc == TTY_OK && count != static_cast<int>(command.size()))
        rc = TTY_WRITE_ERROR;
    if (rc == TTY_OK && format == Reply::None)
        return true;

    char buffer[80] {};
    if (rc == TTY_OK)
    {
        if (format == Reply::Byte || format == Reply::Motor)
        {
            // GXU returns an unframed 0 when monitoring is disabled.
            rc = tty_read_expanded(PortFD, buffer, 1, seconds, micros, &count);
            if (format == Reply::Motor && rc == TTY_OK && count == 1 && buffer[0] != '0')
            {
                int rest = 0;
                rc = tty_nread_section_expanded(PortFD, buffer + 1, sizeof(buffer) - 1, '#', seconds, micros, &rest);
                count += rest;
                format = Reply::Frame;
            }
        }
        else
            rc = tty_nread_section_expanded(PortFD, buffer, sizeof(buffer), '#', seconds, micros, &count);
    }
    if (rc != TTY_OK || count < 1 || (format == Reply::Frame && buffer[count - 1] != '#'))
    {
        char error[128] {};
        tty_error_msg(rc, error, sizeof(error));
        LOGF_ERROR("%s failed (%s).", command.c_str(), error);
        if (diagnosticDeadline)
            *diagnosticDeadline = Clock::now();
        tcflush(PortFD, TCIFLUSH);
        return false;
    }
    if (format == Reply::Frame)
        --count;
    if (count == 0 || memchr(buffer, 0, count))
        return false;
    response.assign(buffer, count);
    // Packed :Gu# contains non-UTF-8 bytes. Keep them out of INDI XML.
    if (command != ":Gu#")
        LOGF_DEBUG("<- %s", response.c_str());
    return true;
}

std::string LX200_OnStep_OpenAstroExplorer::query(const std::string &command, Reply format)
{
    std::string response;
    exchange(command, format, response);
    return response;
}

bool LX200_OnStep_OpenAstroExplorer::accept(const std::string &command)
{
    if (isSimulation())
        return true;
    const auto response = query(command, Reply::Byte);
    if (response == "1")
        return true;
    const auto error = response.empty() ? std::string() : query(":GE#");
    rejected(command, commandFailure(error));
    LOGF_ERROR("OnStepX rejected %s (command error %s).", command.c_str(), error.c_str());
    return false;
}

bool LX200_OnStep_OpenAstroExplorer::send(const std::string &command, bool checkError)
{
    if (isSimulation())
        return true;
    std::string unused;
    if (!exchange(command, Reply::None, unused))
        return false;
    // :GE# describes only the last command on this channel. Read it before
    // returning to the INDI event loop or polling any other property.
    if (checkError)
    {
        const auto error = query(":GE#");
        if (error != "00")
        {
            rejected(command, commandFailure(error));
            LOGF_ERROR("OnStepX could not execute %s (command error %s).", command.c_str(), error.c_str());
            return false;
        }
    }
    return true;
}

bool LX200_OnStep_OpenAstroExplorer::readNumber(const std::string &command, double &value, char suffix, bool *reportedNaN)
{
    auto text = query(command);
    if (suffix && !text.empty() && text.back() == suffix)
        text.pop_back();
    char *end = nullptr;
    errno = 0;
    const double number = std::strtod(text.c_str(), &end);
    if (reportedNaN)
        *reportedNaN = std::isnan(number) && *end == '\0';
    if (end == text.c_str() || *end != '\0' || errno == ERANGE || !std::isfinite(number))
        return false;
    value = number;
    return true;
}

bool LX200_OnStep_OpenAstroExplorer::Handshake()
{
    if (isSimulation())
        return true;

    // USB serial may reset the board on open. Retry identity, never motion.
    for (int attempt = 0; attempt < 2; ++attempt)
    {
        tcflush(PortFD, TCIFLUSH);
        const auto product = query(":GVP#");
        if (product == "On-Step" || product == "OnStepX" || product == "OnStep")
        {
            firmware[3].setText(product.c_str());
            return true;
        }
    }
    LOG_ERROR("No OnStepX product identification received.");
    return false;
}

bool LX200_OnStep_OpenAstroExplorer::setTarget(double ra, double dec)
{
    if (moving() || polarMoving() || TrackState == SCOPE_PARKING || TrackState == SCOPE_SLEWING || isParked())
    {
        LOG_WARN("Stop the current motion and unpark before setting a target.");
        return false;
    }
    return accept(":Sr" + sexagesimal(ra, true) + "#") && accept(":Sd" + sexagesimal(dec, false) + "#");
}

bool LX200_OnStep_OpenAstroExplorer::Goto(double ra, double dec)
{
    if (!setTarget(ra, dec))
        return false;
    if (!isSimulation())
    {
        const auto code = query(":MS#", Reply::Byte);
        if (code != "0")
        {
            const auto reason = slewFailureReason(code.empty() ? 0 : code[0]);
            rejected("GoTo", reason);
            LOGF_ERROR("GoTo failed (%s).", reason);
            return false;
        }
    }
    targetRA = ra;
    targetDEC = dec;
    slewOnly = CoordSP.isSwitchOn("SLEW");
    gotoActive = true;
    TrackState = SCOPE_SLEWING;
    return true;
}

bool LX200_OnStep_OpenAstroExplorer::Sync(double ra, double dec)
{
    if (!setTarget(ra, dec))
        return false;
    if (!isSimulation())
    {
        const auto result = query(":CM#");
        if (result != "N/A")
        {
            if (result == "E6")
            {
                char reason[128];
                if (poleLimit && *poleLimit < 90 && std::abs(dec) > *poleLimit)
                    snprintf(reason, sizeof(reason), "Declination %.3f outside Sync pole limit +/-%.3f deg", dec, *poleLimit);
                else
                    snprintf(reason, sizeof(reason), "Check axis limits and the Sync pole limit");
                rejected("Sync (E6)", reason);
                LOGF_ERROR("OnStepX Sync rejected (E6). %s.", reason);
            }
            else
            {
                rejected("Sync", slewFailureReason(result.size() == 2 && result[0] == 'E' ? result[1] : 0));
                LOGF_ERROR("OnStepX sync failed (%s).", result.c_str());
            }
            return false;
        }
    }
    currentRA = ra;
    currentDEC = dec;
    EqNP[AXIS_RA].setValue(ra);
    EqNP[AXIS_DE].setValue(dec);
    if (!isSimulation() && alignStatus.getState() == IPS_BUSY)
    {
        readAlignment();
        alignStatus.apply();
        alignError.apply();
    }
    return true;
}

bool LX200_OnStep_OpenAstroExplorer::updateTime(ln_date *utc, double offset)
{
    if (!std::isfinite(offset) || std::abs(offset) > 14)
        return false;
    ln_zonedate local {};
    ln_date_to_zonedate(utc, &local, std::lround(offset * 3600));
    // OnStep stores the hours added to local time to obtain UTC.
    const int minutes = std::lround(std::abs(offset) * 60);
    char zone[16], date[24], time[24];
    snprintf(zone, sizeof(zone), ":SG%c%02d:%02d#", offset > 0 ? '-' : '+', minutes / 60, minutes % 60);
    // Site::strToDate in 10.28q consumes only the first two year digits.
    // Its two-digit year window starts at 21 and ends at 20.
    if (local.years < 2021 || local.years > 2120)
        return false;
    snprintf(date, sizeof(date), ":SC%02d/%02d/%02d#", local.months, local.days, local.years % 100);
    snprintf(time, sizeof(time), ":SL%02d:%02d:%02d#", local.hours, local.minutes,
             std::min(59, static_cast<int>(local.seconds + 0.0001)));
    nextDiagnostics = {};
    return accept(zone) && accept(date) && accept(time);
}

bool LX200_OnStep_OpenAstroExplorer::sendScopeTime()
{
    // This build has no RTC/GPS. Do not export the cold-start clock to Ekos.
    if (query(":GX89#", Reply::Byte) != "0")
    {
        LOG_INFO("Waiting for date and time from the INDI client.");
        return false;
    }
    auto date = query(":GX81#");
    auto time = query(":GX80#");
    auto zone = query(":GG#");
    int month, day, year, hours, minutes;
    double ut;
    if (date.size() != 8 || sscanf(date.c_str(), "%2d/%2d/%2d", &month, &day, &year) != 3 ||
            month < 1 || month > 12 || day < 1 || day > 31 || !parseCoordinate(time, true, ut) ||
            zone.empty() || sscanf(zone.c_str(), "%3d:%2d", &hours, &minutes) != 2 ||
            std::abs(hours) > 14 || minutes < 0 || minutes > 59)
        return false;
    char utc[32], offset[16];
    snprintf(utc, sizeof(utc), "%04d-%02d-%02dT%s", year + (year > 20 ? 2000 : 2100), month, day, time.c_str());
    snprintf(offset, sizeof(offset), "%.2f", (zone[0] == '-' ? 1 : -1) * (std::abs(hours) + minutes / 60.0));
    TimeTP[UTC].setText(utc);
    TimeTP[OFFSET].setText(offset);
    TimeTP.setState(IPS_OK);
    TimeTP.apply();
    return true;
}

bool LX200_OnStep_OpenAstroExplorer::updateLocation(double latitude, double longitude, double elevation)
{
    if (!std::isfinite(latitude) || std::abs(latitude) > 90 || !std::isfinite(longitude) ||
            longitude < 0 || longitude > 360 || !std::isfinite(elevation) || elevation < -100 || elevation >= 20000)
        return false;
    const double west = longitude > 180 ? 360 - longitude : -longitude;
    return accept(":Sg" + sexagesimal(west, false, true) + "#") &&
           accept(":St" + sexagesimal(latitude, false) + "#") &&
           accept(":Sv" + std::to_string(elevation) + "#");
}

bool LX200_OnStep_OpenAstroExplorer::sendScopeLocation()
{
    double lat, west, elevation;
    if (!parseCoordinate(query(":GtH#"), false, lat) || !parseCoordinate(query(":GgH#"), false, west, true) ||
            !readNumber(":Gv#", elevation))
        return false;
    const double longitude = west > 0 ? 360 - west : -west;
    updateObserverLocation(lat, longitude, elevation);
    LocationNP[LOCATION_LATITUDE].setValue(lat);
    LocationNP[LOCATION_LONGITUDE].setValue(longitude);
    LocationNP[LOCATION_ELEVATION].setValue(elevation);
    LocationNP.setState(IPS_OK);
    LocationNP.apply();
    return true;
}

bool LX200_OnStep_OpenAstroExplorer::readMount()
{
    // :GU# ends with mount type, pier side, two rate indices and the error
    // encoded as '0' + error (including punctuation for errors 10..15).
    const auto raw = query(":GU#");
    const auto n = raw.size();
    const auto park = raw.find_first_of("pIPF");
    if (n < 6 || park == std::string::npos || raw[n - 5] != 'E' ||
            !strchr("oTW", raw[n - 4]) || raw[n - 3] < '0' || raw[n - 3] > '2' ||
            raw[n - 2] < '0' || raw[n - 2] > '0' + 10 || raw.back() < '0' || raw.back() > '0' + 15)
    {
        LOGF_ERROR("Expected OnStepX GEM status, received '%s'.", raw.c_str());
        return false;
    }
    double ra, dec;
    if (!parseCoordinate(query(":GRH#"), true, ra) || !parseCoordinate(query(":GDH#"), false, dec))
    {
        LOG_ERROR("Invalid OnStepX coordinates.");
        return false;
    }
    currentRA = ra;
    currentDEC = dec;
    const auto has = [&raw](char flag) { return raw.find(flag) != std::string::npos; };
    const int error = raw.back() - '0';
    // A missing BME280 raises a status alert, but does not inhibit motion.
    const bool motionOK = error == 0 || error == 13;
    const bool parked = raw[park] == 'P', parking = raw[park] == 'I', failed = raw[park] == 'F';
    const bool slewing = !has('N') || has('h');
    bool tracking = !has('n');
    if (parked != isParked() || (!parking && ParkSP.getState() == IPS_BUSY) || ParkSP.findOnSwitchIndex() < 0)
        SyncParkStatus(parked);
    if (parking && ParkSP.getState() != IPS_BUSY)
    {
        ParkSP.reset();
        ParkSP[PARK].setState(ISS_ON);
        ParkSP.setState(IPS_BUSY);
        ParkSP.apply();
    }
    if (failed && ParkSP.getState() != IPS_ALERT)
    {
        ParkSP.setState(IPS_ALERT);
        ParkSP.apply();
        LOG_ERROR("OnStepX parking failed.");
    }
    if (HomeSP.getState() == IPS_BUSY && !slewing)
    {
        HomeSP.reset();
        HomeSP.setState(has('H') ? IPS_OK : IPS_ALERT);
        HomeSP.apply();
    }
    if (gotoActive && !slewing)
    {
        gotoActive = false;
        if (!parking && !parked && !failed && motionOK && tracking == slewOnly)
        {
            if (!SetTrackEnabled(!slewOnly))
                return false;
            tracking = !slewOnly;
        }
    }

    const auto previousPier = getPierSide();
    const bool wasTracking = TrackState == SCOPE_TRACKING;
    TrackState = parked ? SCOPE_PARKED : parking ? SCOPE_PARKING : slewing ? SCOPE_SLEWING :
                 tracking ? SCOPE_TRACKING : SCOPE_IDLE;
    setPierSide(has('T') ? PIER_EAST : has('W') ? PIER_WEST : PIER_UNKNOWN);
    NewRaDec(currentRA, currentDEC);

    // Manual RA motion and a GoTo are different states. Ekos measures
    // rotation from these coordinate updates, then sends MOTION_WE off.
    if (moving())
        refreshMotion(!parked && !parking && !slewing && motionOK && (has('g') || has('G')));

    const IPState state = error || failed ? IPS_ALERT : IPS_OK;
    if (mountError != error || pausedAtHome != has('w') || previousPier != getPierSide() ||
            wasTracking != (TrackState == SCOPE_TRACKING))
        nextDiagnostics = {};
    mountError = error;
    pausedAtHome = has('w');

    static const char *errors[] = {"None", "Motor fault", "Horizon limit", "Limit switch", "Declination limit",
        "Azimuth limit", "Under pole limit", "Meridian limit", "Sync", "Park", "GoTo / sync", "Unspecified",
        "Overhead limit", "Weather initialization", "Site initialization", "Nonvolatile memory"};
    const bool statusChanged = status.getState() != state || raw != status[0].getText();
    if (statusChanged)
    {
        status[0].setText(raw.c_str());
        status[1].setText(has('w') ? "Paused at home" : has('h') ? "Homing" : slewing ? "Slewing" :
                          has('G') ? "Guiding" : has('g') ? "Manual motion" :
                          has('H') ? "Home" : tracking ? "Tracking" : "Idle");
        status[2].setText(parked ? "Parked" : parking ? "Parking" : failed ? "Failed" : "Unparked");
        status[3].setText(errors[error]);
        status.setState(state);
        status.apply();
        if (error)
            LOGF_WARN("OnStepX reports %s.", errors[error]);
    }

    auto select = [](INDI::PropertySwitch &property, int index)
    {
        if (property.findOnSwitchIndex() != index || property.getState() != IPS_OK)
        {
            property.reset();
            property[index].setState(ISS_ON);
            property.setState(IPS_OK);
            property.apply();
        }
    };
    // GR_CUSTOM (10) has no matching preset. Reapply the selected INDI
    // rate before the next manual move, even if Ekos skips setSlewRate().
    if (raw[n - 2] == '0' + 10)
    {
        if (statusChanged || SlewRateSP.getState() != IPS_IDLE)
        {
            SlewRateSP.setState(IPS_IDLE);
            SlewRateSP.apply();
        }
    }
    else
        select(SlewRateSP, raw[n - 2] - '0');
    select(autoFlip, has('a'));
    select(flipMode, has('u') ? 2 : (has('v') || !hasNewStatus) ? 1 : 0);
    select(compensation, has('t') ? 0 : has('r') ? 1 : 2);
    if (has('r') || has('t'))
        select(trackAxes, !has('s'));
    const double rate = 0.25 * (1 << (raw[n - 3] - '0'));
    if (guideRate.getState() != IPS_OK || guideRate[0].getValue() != rate)
    {
        guideRate[0].setValue(rate);
        guideRate[1].setValue(rate);
        guideRate.setState(IPS_OK);
        guideRate.apply();
    }
    return true;
}
