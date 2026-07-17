/*
    LX200 OnStep OpenAstroExplorer

    The standard OnStep driver owns all mount behavior. This specialization
    only adds the OpenAstroExplorer F1/F2 polar-adjustment axes and routes
    coordinate/tracking requests through INDI's canonical state machine.

    Copyright (C) 2003-2026 Jasem Mutlaq (mutlaqja@ikarustech.com)
    Copyright (C) 2026 Danny Nguyen

    This library is free software; you can redistribute it and/or
    modify it under the terms of the GNU Lesser General Public
    License as published by the Free Software Foundation; either
    version 2.1 of the License, or (at your option) any later version.
*/

#include "lx200_OnStep_OpenAstroExplorer.h"

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>

#define POLAR_ADJUSTMENT_TAB "Polar Adjustment"

LX200_OnStep_OpenAstroExplorer::LX200_OnStep_OpenAstroExplorer()
{
    setVersion(1, 1);
}

const char *LX200_OnStep_OpenAstroExplorer::getDefaultName()
{
    return "LX200 OnStep OpenAstroExplorer";
}

bool LX200_OnStep_OpenAstroExplorer::initProperties()
{
    if (!LX200_OnStep::initProperties())
        return false;

    OAEAltitudeJogNP[0].fill("ALTITUDE_OFFSET", "Altitude correction (D:M:S)", "%10.6m",
                             -3.0, 3.0, 1.0 / 3600.0, 0.0);
    OAEAltitudeJogNP.fill(getDeviceName(), "OAE_ALTITUDE_JOG", "Polar altitude correction",
                          POLAR_ADJUSTMENT_TAB, IP_RW, 0, IPS_IDLE);

    OAEAltitudeJogSP[0].fill("JOG", "Jog altitude", ISS_OFF);
    OAEAltitudeJogSP.fill(getDeviceName(), "OAE_ALTITUDE_JOG_COMMAND", "Apply altitude correction",
                          POLAR_ADJUSTMENT_TAB, IP_RW, ISR_ATMOST1, 0, IPS_IDLE);

    OAEAzimuthJogNP[0].fill("AZIMUTH_OFFSET", "Azimuth correction (D:M:S)", "%10.6m",
                            -3.0, 3.0, 1.0 / 3600.0, 0.0);
    OAEAzimuthJogNP.fill(getDeviceName(), "OAE_AZIMUTH_JOG", "Polar azimuth correction",
                         POLAR_ADJUSTMENT_TAB, IP_RW, 0, IPS_IDLE);

    OAEAzimuthJogSP[0].fill("JOG", "Jog azimuth", ISS_OFF);
    OAEAzimuthJogSP.fill(getDeviceName(), "OAE_AZIMUTH_JOG_COMMAND", "Apply azimuth correction",
                         POLAR_ADJUSTMENT_TAB, IP_RW, ISR_ATMOST1, 0, IPS_IDLE);

    return true;
}

bool LX200_OnStep_OpenAstroExplorer::updateProperties()
{
    if (!LX200_OnStep::updateProperties())
        return false;

    if (isConnected())
    {
        resetPolarAdjustmentState();
        if (isSimulation())
            setSimulatedPolarScales();
        else
            queryPolarAdjustmentAxes();

        defineProperty(OAEAltitudeJogNP);
        defineProperty(OAEAltitudeJogSP);
        defineProperty(OAEAzimuthJogNP);
        defineProperty(OAEAzimuthJogSP);
    }
    else
    {
        deleteProperty(OAEAltitudeJogNP);
        deleteProperty(OAEAltitudeJogSP);
        deleteProperty(OAEAzimuthJogNP);
        deleteProperty(OAEAzimuthJogSP);
        resetPolarAdjustmentState();
    }

    return true;
}

bool LX200_OnStep_OpenAstroExplorer::ISNewNumber(const char *dev, const char *name, double values[],
        char *names[], int n)
{
    if (dev != nullptr && strcmp(dev, getDeviceName()) == 0)
    {
        if (OAEAltitudeJogNP.isNameMatch(name))
            return processPolarAdjustmentNumber(OAEAltitudeJogNP, "altitude", values, names, n);

        if (OAEAzimuthJogNP.isNameMatch(name))
            return processPolarAdjustmentNumber(OAEAzimuthJogNP, "azimuth", values, names, n);

        // LX200_OnStep carries a legacy EQUATORIAL_EOD_COORD override that
        // bypasses the current INDI BUSY/finished state transition. Ekos uses
        // that transition to sequence GOTO, sync, and polar-alignment slews.
        if (EqNP.isNameMatch(name))
            return INDI::Telescope::ISNewNumber(dev, name, values, names, n);
    }

    return LX200_OnStep::ISNewNumber(dev, name, values, names, n);
}

bool LX200_OnStep_OpenAstroExplorer::ISNewSwitch(const char *dev, const char *name, ISState *states,
        char *names[], int n)
{
    if (dev != nullptr && strcmp(dev, getDeviceName()) == 0)
    {
        if (OAEAltitudeJogSP.isNameMatch(name))
        {
            OAEAltitudeJogSP.update(states, names, n);
            const bool jogRequested = OAEAltitudeJogSP[0].getState() == ISS_ON;
            OAEAltitudeJogSP.reset();
            if (!jogRequested)
            {
                OAEAltitudeJogSP.setState(IPS_IDLE);
                OAEAltitudeJogSP.apply();
                return true;
            }

            return processPolarJog(OAEAltitudeJogSP, "altitude", 1, OAEAltitudeJogNP,
                                   OAEAltitudeAxisAvailable, OAEAltitudeArcsecondsPerRawStep);
        }

        if (OAEAzimuthJogSP.isNameMatch(name))
        {
            OAEAzimuthJogSP.update(states, names, n);
            const bool jogRequested = OAEAzimuthJogSP[0].getState() == ISS_ON;
            OAEAzimuthJogSP.reset();
            if (!jogRequested)
            {
                OAEAzimuthJogSP.setState(IPS_IDLE);
                OAEAzimuthJogSP.apply();
                return true;
            }

            return processPolarJog(OAEAzimuthJogSP, "azimuth", 2, OAEAzimuthJogNP,
                                   OAEAzimuthAxisAvailable, OAEAzimuthArcsecondsPerRawStep);
        }

        // Let the current INDI implementation update TrackState and restore
        // the previous switch selection when the controller rejects a request.
        if (TrackStateSP.isNameMatch(name))
            return INDI::Telescope::ISNewSwitch(dev, name, states, names, n);
    }

    return LX200_OnStep::ISNewSwitch(dev, name, states, names, n);
}

bool LX200_OnStep_OpenAstroExplorer::SetTrackEnabled(bool enabled)
{
    if (isSimulation())
        return true;

    const char *command = enabled ? ":Te#" : ":Td#";
    char response[RB_MAX_LEN] = {0};
    const int result = getCommandSingleCharResponse(PortFD, response, command);
    if (result == 1 && response[0] == '1')
        return true;

    if (result != 1)
    {
        LOGF_ERROR("OnStep failed to respond while %s tracking (result %d).",
                   enabled ? "enabling" : "disabling", result);
        return false;
    }

    char errorResponse[RB_MAX_LEN] = {0};
    const int errorResult = getCommandSingleCharErrorOrLongResponse(PortFD, errorResponse, ":GE#");
    if (errorResult > 0)
    {
        LOGF_ERROR("OnStep rejected %s tracking (response <%c>, command error <%s>).",
                   enabled ? "enabling" : "disabling", response[0] ? response[0] : '?', errorResponse);
    }
    else
    {
        LOGF_ERROR("OnStep rejected %s tracking (response <%c>; error query failed with result %d).",
                   enabled ? "enabling" : "disabling", response[0] ? response[0] : '?', errorResult);
    }

    return false;
}

void LX200_OnStep_OpenAstroExplorer::resetPolarAdjustmentState()
{
    OAEAltitudeAxisAvailable = false;
    OAEAzimuthAxisAvailable = false;
    OAEAltitudeArcsecondsPerRawStep = std::numeric_limits<double>::quiet_NaN();
    OAEAzimuthArcsecondsPerRawStep = std::numeric_limits<double>::quiet_NaN();
    OAEAltitudeJogSP.reset();
    OAEAzimuthJogSP.reset();
    OAEAltitudeJogSP.setState(IPS_IDLE);
    OAEAzimuthJogSP.setState(IPS_IDLE);
}

void LX200_OnStep_OpenAstroExplorer::setSimulatedPolarScales()
{
    OAEAltitudeAxisAvailable = true;
    OAEAzimuthAxisAvailable = true;
    OAEAltitudeArcsecondsPerRawStep = 0.25;
    OAEAzimuthArcsecondsPerRawStep = 0.25;
    OAEAltitudeJogSP.setState(IPS_OK);
    OAEAzimuthJogSP.setState(IPS_OK);
}

void LX200_OnStep_OpenAstroExplorer::queryPolarAdjustmentAxes()
{
    OAEAltitudeAxisAvailable = queryPolarAxis(1, "F1 altitude", OAEAltitudeArcsecondsPerRawStep);
    OAEAltitudeJogSP.setState(OAEAltitudeAxisAvailable ? IPS_OK : IPS_ALERT);

    OAEAzimuthAxisAvailable = queryPolarAxis(2, "F2 azimuth", OAEAzimuthArcsecondsPerRawStep);
    OAEAzimuthJogSP.setState(OAEAzimuthAxisAvailable ? IPS_OK : IPS_ALERT);
}

bool LX200_OnStep_OpenAstroExplorer::queryPolarAxis(int axisNumber, const char *axisLabel, double &scale)
{
    return queryPolarAxisAvailability(axisNumber, axisLabel) && queryPolarAxisScale(axisNumber, axisLabel, scale);
}

bool LX200_OnStep_OpenAstroExplorer::queryPolarAxisAvailability(int axisNumber, const char *axisLabel)
{
    char command[CMD_MAX_LEN] = {0};
    const int written = snprintf(command, sizeof(command), ":F%da#", axisNumber);
    if (written < 0 || static_cast<size_t>(written) >= sizeof(command))
        return false;

    char response[RB_MAX_LEN] = {0};
    const int result = getCommandSingleCharResponse(PortFD, response, command);
    const bool available = result == 1 && response[0] == '1';
    if (!available)
    {
        LOGF_ERROR("OAE %s axis is unavailable (command %s, response <%c>, result %d).",
                   axisLabel, command, response[0] ? response[0] : '?', result);
    }

    return available;
}

bool LX200_OnStep_OpenAstroExplorer::queryPolarAxisScale(int axisNumber, const char *axisLabel, double &scale)
{
    char command[CMD_MAX_LEN] = {0};
    const int written = snprintf(command, sizeof(command), ":F%du#", axisNumber);
    if (written < 0 || static_cast<size_t>(written) >= sizeof(command))
        return false;

    char response[RB_MAX_LEN] = {0};
    const int result = getCommandSingleCharErrorOrLongResponse(PortFD, response, command);
    double parsedScale = 0.0;
    if (result <= 0 || !parsePositiveFiniteDouble(response, parsedScale))
    {
        LOGF_ERROR("OAE %s scale query failed (command %s, response <%s>, result %d).",
                   axisLabel, command, response, result);
        return false;
    }

    scale = parsedScale;
    LOGF_DEBUG("OAE %s scale is %g arcsec/raw-step.", axisLabel, scale);
    return true;
}

bool LX200_OnStep_OpenAstroExplorer::parsePositiveFiniteDouble(const char *response, double &value) const
{
    if (response == nullptr)
        return false;

    const char *start = response;
    while (*start == ' ' || *start == '\t' || *start == '\r' || *start == '\n')
        start++;

    errno = 0;
    char *end = nullptr;
    const double parsed = std::strtod(start, &end);
    if (start == end || errno == ERANGE)
        return false;

    while (*end == ' ' || *end == '\t' || *end == '\r' || *end == '\n')
        end++;

    if (*end != '\0' || !std::isfinite(parsed) || parsed <= 0.0)
        return false;

    value = parsed;
    return true;
}

bool LX200_OnStep_OpenAstroExplorer::processPolarAdjustmentNumber(INDI::PropertyNumber &property,
        const char *axisLabel, double values[], char *names[], int n)
{
    property.update(values, names, n);
    const double signedDegrees = property[0].getValue();
    const bool valid = std::isfinite(signedDegrees) && signedDegrees >= -3.0 && signedDegrees <= 3.0;

    property.setState(valid ? IPS_OK : IPS_ALERT);
    property.apply();
    if (!valid)
        LOGF_ERROR("OAE %s correction is invalid: %g degrees.", axisLabel, signedDegrees);

    return valid;
}

bool LX200_OnStep_OpenAstroExplorer::formatPolarJogCommand(int axisNumber, int64_t rawSteps, char *command,
        size_t commandLength) const
{
    const int written = snprintf(command, commandLength, ":F%dr%lld#", axisNumber,
                                 static_cast<long long>(rawSteps));
    return written >= 0 && static_cast<size_t>(written) < commandLength;
}

bool LX200_OnStep_OpenAstroExplorer::processPolarJog(INDI::PropertySwitch &commandProperty,
        const char *axisLabel, int axisNumber, INDI::PropertyNumber &offsetProperty, bool axisAvailable,
        double arcsecondsPerRawStep)
{
    const double signedDegrees = offsetProperty[0].getValue();
    if (!std::isfinite(signedDegrees) || signedDegrees < -3.0 || signedDegrees > 3.0)
    {
        LOGF_ERROR("OAE %s jog rejected: invalid correction %g degrees.", axisLabel, signedDegrees);
        commandProperty.setState(IPS_ALERT);
        commandProperty.apply();
        return false;
    }

    if (!axisAvailable || !std::isfinite(arcsecondsPerRawStep) || arcsecondsPerRawStep <= 0.0)
    {
        LOGF_ERROR("OAE %s jog rejected: F%d is unavailable or has invalid scale %g.",
                   axisLabel, axisNumber, arcsecondsPerRawStep);
        commandProperty.setState(IPS_ALERT);
        commandProperty.apply();
        return false;
    }

    const double rawStepsDouble = signedDegrees * 3600.0 / arcsecondsPerRawStep;
    if (!std::isfinite(rawStepsDouble) ||
            rawStepsDouble < static_cast<double>(std::numeric_limits<int64_t>::min()) ||
            rawStepsDouble > static_cast<double>(std::numeric_limits<int64_t>::max()))
    {
        LOGF_ERROR("OAE %s jog rejected: raw-step conversion overflow.", axisLabel);
        commandProperty.setState(IPS_ALERT);
        commandProperty.apply();
        return false;
    }

    const int64_t rawSteps = std::llround(rawStepsDouble);
    char command[CMD_MAX_LEN] = {0};
    if (!formatPolarJogCommand(axisNumber, rawSteps, command, sizeof(command)))
    {
        commandProperty.setState(IPS_ALERT);
        commandProperty.apply();
        return false;
    }

    if (rawSteps == 0 || isSimulation())
    {
        commandProperty.setState(IPS_OK);
        commandProperty.apply();
        return true;
    }

    LOGF_DEBUG("OAE %s jog: %g degrees -> %lld raw steps (%s).", axisLabel, signedDegrees,
               static_cast<long long>(rawSteps), command);
    if (!sendOnStepCommandBlind(command))
    {
        LOGF_ERROR("OAE %s jog command failed: %s", axisLabel, command);
        commandProperty.setState(IPS_ALERT);
        commandProperty.apply();
        return false;
    }

    commandProperty.setState(IPS_OK);
    commandProperty.apply();
    return true;
}

bool LX200_OnStep_OpenAstroExplorer::saveConfigItems(FILE *fp)
{
    if (!LX200_OnStep::saveConfigItems(fp))
        return false;

    OAEAltitudeJogNP.save(fp);
    OAEAzimuthJogNP.save(fp);
    return true;
}
