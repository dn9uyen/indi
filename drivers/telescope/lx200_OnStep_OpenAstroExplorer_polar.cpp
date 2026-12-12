/*
    OpenAstroExplorer with OnStepX
    Copyright (C) 2003-2026 Jasem Mutlaq (mutlaqja@ikarustech.com)
    Copyright (C) 2026 Danny Nguyen

    SPDX-License-Identifier: LGPL-2.1-or-later
*/

#include "lx200_OnStep_OpenAstroExplorer.h"

#include <cmath>
#include <limits>

namespace
{
constexpr auto GROUP = "Polar Adjustment";
constexpr double ARCSECONDS = 3600;

bool validStep(double value)
{
    return value >= std::numeric_limits<int32_t>::min() && value <= std::numeric_limits<int32_t>::max() &&
           value == std::trunc(value);
}
}

void LX200_OnStep_OpenAstroExplorer::initPolarControls()
{
    stepSize[0].fill("ARCSECONDS", "Step (arcsec)", "%.0f", 1, 600, 1, 10);
    stepSize.fill(getDeviceName(), "OAE_POLAR_STEP", "Fine adjustment", GROUP, IP_RW, 0, IPS_IDLE);
    stepSize.load();

    reverse[0].fill("ALTITUDE", "Altitude", ISS_OFF);
    reverse[1].fill("AZIMUTH", "Azimuth", ISS_OFF);
    reverse.fill(getDeviceName(), "OAE_POLAR_REVERSE", "Reverse direction", GROUP, IP_RW, ISR_NOFMANY, 0, IPS_IDLE);
    reverse.load();

    polarStop[0].fill("STOP", "Stop both axes", ISS_OFF);
    polarStop.fill(getDeviceName(), "OAE_POLAR_STOP", "Polar motion", GROUP, IP_RW, ISR_ATMOST1, 0, IPS_IDLE);
    polarCenter[0].fill("ALTITUDE", "Mark altitude center", ISS_OFF);
    polarCenter[1].fill("AZIMUTH", "Mark azimuth center", ISS_OFF);
    polarCenter.fill(getDeviceName(), "OAE_POLAR_CENTER", "Set reference here", GROUP, IP_RW, ISR_ATMOST1, 0, IPS_IDLE);

    for (auto &axis : polar)
    {
        const bool alt = &axis == &polar[0];
        axis.prefix = alt ? ":F1" : ":F2";
        const std::string id = alt ? "OAE_ALTITUDE" : "OAE_AZIMUTH";
        axis.offset[0].fill(alt ? "ALTITUDE_OFFSET" : "AZIMUTH_OFFSET", alt ? "+ Up / - Down" : "+ Right / - Left",
                            "%10.6m", -3, 3, 1.0 / ARCSECONDS, 0);
        axis.offset.fill(getDeviceName(), (id + "_JOG").c_str(), alt ? "Altitude (D:M:S)" : "Azimuth (D:M:S)",
                         GROUP, IP_RW, 0, IPS_IDLE);
        axis.offset.load();

        axis.action[0].fill("JOG", "Apply correction", ISS_OFF);
        axis.action[1].fill("MINUS", alt ? "Step down" : "Step left", ISS_OFF);
        axis.action[2].fill("PLUS", alt ? "Step up" : "Step right", ISS_OFF);
        axis.action.fill(getDeviceName(), (id + "_JOG_COMMAND").c_str(), alt ? "Move altitude" : "Move azimuth",
                         GROUP, IP_RW, ISR_ATMOST1, 0, IPS_IDLE);

        axis.travel[0].fill("MINUS", alt ? "Down" : "Left", "%10.6m", 0, 360, 0, 0);
        axis.travel[1].fill("PLUS", alt ? "Up" : "Right", "%10.6m", 0, 360, 0, 0);
        axis.travel.fill(getDeviceName(), (id + "_TRAVEL").c_str(), alt ? "Altitude remaining" : "Azimuth remaining",
                         GROUP, IP_RO, 0, IPS_IDLE);
    }
}

void LX200_OnStep_OpenAstroExplorer::updatePolarControls()
{
    polarStop.reset();
    polarStop.setState(IPS_IDLE);
    polarCenter.reset();
    polarCenter.setState(IPS_IDLE);
    if (isConnected())
    {
        defineProperty(stepSize);
        defineProperty(polarStop);
    }
    else
    {
        deleteProperty(stepSize);
        deleteProperty(polarStop);
    }
    for (auto &axis : polar)
    {
        axis.arcsecPerStep = 0;
        axis.target.reset();
        axis.stopping = false;
        axis.action.reset();
        axis.action.setState(IPS_ALERT);
        axis.travel.setState(IPS_ALERT);
        axis.travel[0].setValue(0);
        axis.travel[1].setValue(0);
        if (isConnected())
        {
            detectAxis(axis);
            defineProperty(axis.offset);
            defineProperty(axis.action);
            defineProperty(axis.travel);
            if (axis.arcsecPerStep == 0)
                LOGF_WARN("%s polar adjustment unavailable. Check axis settings and reconnect.", axis.prefix.c_str());
            else
                showTravel(axis);
        }
        else
        {
            deleteProperty(axis.offset);
            deleteProperty(axis.action);
            deleteProperty(axis.travel);
        }
    }
    if (isConnected())
    {
        defineProperty(reverse);
        defineProperty(polarCenter);
    }
    else
    {
        deleteProperty(reverse);
        deleteProperty(polarCenter);
    }
}

void LX200_OnStep_OpenAstroExplorer::detectAxis(PolarAxis &axis)
{
    if (isSimulation())
    {
        axis.arcsecPerStep = 1.0 / (&axis == &polar[0] ? 16.5218306 : 8.89636945);
        axis.minimum = 0;
        axis.maximum = std::lround(22000 / axis.arcsecPerStep);
        axis.position = axis.maximum / 2;
    }
    else
    {
        // Config.h assigns one virtual micron per arcsecond. Lowercase
        // i/m/g/s address raw microsteps, independently calibrated per axis.
        double scale, minimum, maximum;
        if (query(axis.prefix + "a#", Reply::Byte) != "1" ||
                !readNumber(axis.prefix + "u#", scale) || scale <= 0 ||
                !readNumber(axis.prefix + "i#", minimum) || !validStep(minimum) ||
                !readNumber(axis.prefix + "m#", maximum) || !validStep(maximum) || minimum >= maximum)
            return;
        axis.minimum = minimum;
        axis.maximum = maximum;
        bool inMotion;
        if (!readPosition(axis, inMotion))
            return;
        axis.arcsecPerStep = scale;
        if (inMotion)
            axis.stopping = true; // Follow motion already in progress, without issuing a new move.
    }
    axis.action.setState(axis.stopping ? IPS_BUSY : IPS_OK);
}

bool LX200_OnStep_OpenAstroExplorer::readPosition(PolarAxis &axis, bool &inMotion)
{
    if (isSimulation())
    {
        if (axis.target && !axis.stopping)
            axis.position = *axis.target;
        inMotion = false;
        return true;
    }

    auto state = query(axis.prefix + "T#");
    double position;
    if (state.size() != 2 || (state[0] != 'M' && state[0] != 'S') || state[1] < '1' || state[1] > '5' ||
            !readNumber(axis.prefix + "g#", position) || !validStep(position) ||
            position < axis.minimum || position > axis.maximum)
        return false;
    inMotion = state[0] == 'M';
    axis.position = position;
    return true;
}

int LX200_OnStep_OpenAstroExplorer::axisSign(const PolarAxis &axis) const
{
    return reverse[&axis == &polar[0] ? 0 : 1].getState() == ISS_ON ? -1 : 1;
}

void LX200_OnStep_OpenAstroExplorer::showTravel(PolarAxis &axis)
{
    const int negative = axisSign(axis) > 0 ? 0 : 1;
    axis.travel[negative].setValue((double(axis.position) - axis.minimum) * axis.arcsecPerStep / ARCSECONDS);
    axis.travel[1 - negative].setValue((double(axis.maximum) - axis.position) * axis.arcsecPerStep / ARCSECONDS);
    axis.travel.setState(axis.arcsecPerStep > 0 ? IPS_OK : IPS_ALERT);
    axis.travel.apply();
}

bool LX200_OnStep_OpenAstroExplorer::jog(PolarAxis &axis, int button)
{
    const double arcsec = button == 0 ? axis.offset[0].getValue() * ARCSECONDS :
                          (button == 1 ? -1 : 1) * stepSize[0].getValue();
    if (axis.arcsecPerStep <= 0 || !std::isfinite(arcsec) || std::abs(arcsec) > 3 * ARCSECONDS ||
            (button == 0 ? axis.offset : stepSize).getState() == IPS_ALERT ||
            isParked() || moving() || TrackState == SCOPE_SLEWING || TrackState == SCOPE_PARKING)
    {
        LOGF_WARN("Cannot move %s. Check the correction, mount state and axis availability.", axis.prefix.c_str());
        return false;
    }
    bool inMotion;
    if (!readPosition(axis, inMotion) || inMotion)
    {
        LOGF_WARN("%s is moving or its position is unavailable.", axis.prefix.c_str());
        return false;
    }
    showTravel(axis);
    const auto delta = std::round(arcsec * axisSign(axis) / axis.arcsecPerStep);
    const auto target = axis.position + delta;
    if (!std::isfinite(target) || target < axis.minimum || target > axis.maximum)
    {
        LOGF_WARN("%s correction exceeds remaining travel.", axis.prefix.c_str());
        return false;
    }
    if (delta == 0)
        return true;

    // Relative :Fr uses a cached target in OnStepX and gives no reply. Anchor
    // each correction at the reported position and require the :Fs ACK.
    const int32_t destination = static_cast<int32_t>(target);
    if (!accept(axis.prefix + "s" + std::to_string(destination) + "#"))
        return false;
    axis.target = destination;
    LOGF_INFO("%s moving by %+.2f arcsec.", axis.prefix.c_str(), arcsec);
    SetTimer(FAST_POLL_MS);
    return true;
}

bool LX200_OnStep_OpenAstroExplorer::polarMoving() const
{
    for (const auto &axis : polar)
        if (axis.target || axis.stopping)
            return true;
    return false;
}

void LX200_OnStep_OpenAstroExplorer::pollPolar()
{
    for (auto &axis : polar)
    {
        if (!axis.target && !axis.stopping)
            continue;
        bool inMotion;
        if (!readPosition(axis, inMotion))
        {
            axis.travel.setState(IPS_ALERT);
            axis.travel.apply();
            axis.action.setState(IPS_ALERT);
            axis.action.apply();
            continue;
        }
        showTravel(axis);
        if (inMotion)
            continue;
        const bool reached = !axis.target || axis.position == *axis.target;
        axis.action.setState(axis.stopping ? IPS_IDLE : reached ? IPS_OK : IPS_ALERT);
        if (!axis.stopping && !reached)
            LOGF_WARN("%s stopped before reaching the requested correction.", axis.prefix.c_str());
        axis.action.apply();
        axis.target.reset();
        axis.stopping = false;
    }
    if (!polarMoving() && polarStop.getState() == IPS_BUSY)
    {
        polarStop.setState(IPS_OK);
        polarStop.apply();
    }
}

bool LX200_OnStep_OpenAstroExplorer::stopPolar()
{
    bool ok = true;
    for (auto &axis : polar)
    {
        if (axis.arcsecPerStep <= 0)
            continue;
        if (send(axis.prefix + "Q#"))
            axis.stopping = true;
        else
            ok = false;
    }
    if (polarMoving())
        SetTimer(FAST_POLL_MS);
    return ok;
}

bool LX200_OnStep_OpenAstroExplorer::polarSwitch(const char *name, ISState *states, char *names[], int n)
{
    if (polarCenter.isNameMatch(name))
    {
        const bool valid = polarCenter.update(states, names, n);
        const int index = polarCenter.findOnSwitchIndex();
        polarCenter.reset();
        if (valid && index >= 0)
        {
            // Capital H assigns the configured midpoint without moving.
            // The tracker has no sensors to establish it automatically.
            auto &axis = polar[index];
            bool inMotion;
            bool ok = axis.arcsecPerStep > 0 && !polarMoving() && !moving() && !isParked() &&
                      TrackState != SCOPE_SLEWING && TrackState != SCOPE_PARKING &&
                      readPosition(axis, inMotion) && !inMotion && send(axis.prefix + "H#", true);
            if (ok)
            {
                if (isSimulation())
                    axis.position = axis.maximum / 2;
                ok = readPosition(axis, inMotion) && !inMotion;
                if (ok)
                    showTravel(axis);
            }
            polarCenter.setState(ok ? IPS_OK : IPS_ALERT);
        }
        polarCenter.apply();
        return true;
    }
    if (reverse.isNameMatch(name))
    {
        const bool ok = !polarMoving() && reverse.update(states, names, n);
        reverse.setState(ok ? IPS_OK : IPS_ALERT);
        reverse.apply();
        if (ok)
        {
            for (auto &axis : polar)
                showTravel(axis);
            saveConfig(true, reverse.getName());
        }
        return true;
    }
    if (polarStop.isNameMatch(name))
    {
        if (polarStop.update(states, names, n) && polarStop[0].getState() == ISS_ON)
            polarStop.setState(stopPolar() && polarMoving() ? IPS_BUSY : IPS_ALERT);
        polarStop.reset();
        polarStop.apply();
        return true;
    }
    for (auto &axis : polar)
    {
        if (!axis.action.isNameMatch(name))
            continue;
        const bool valid = axis.action.update(states, names, n);
        const int button = axis.action.findOnSwitchIndex();
        axis.action.reset();
        if (axis.target || axis.stopping)
            LOG_WARN("Wait for the current polar adjustment to finish.");
        else if (!valid)
            axis.action.setState(IPS_ALERT);
        else if (button >= 0)
            axis.action.setState(!jog(axis, button) ? IPS_ALERT : axis.target ? IPS_BUSY : IPS_OK);
        axis.action.apply();
        return true;
    }
    return false;
}
