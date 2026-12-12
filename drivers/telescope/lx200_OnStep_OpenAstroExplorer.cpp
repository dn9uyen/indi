/*
    OpenAstroExplorer with OnStepX
    Copyright (C) 2003-2026 Jasem Mutlaq (mutlaqja@ikarustech.com)
    Copyright (C) 2026 Danny Nguyen

    SPDX-License-Identifier: LGPL-2.1-or-later
*/

#include "lx200_OnStep_OpenAstroExplorer.h"

#include "connectionplugins/connectiontcp.h"
#include "indicom.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace
{
constexpr const char *RATES[] = {"0.25x", "0.5x", "1x", "2x", "4x", "8x", "20x", "48x", "Half-Max", "Max"};
constexpr double SIM_RATES[] = {0.25, 0.5, 1, 2, 4, 8, 20, 48, 120, 240};

bool validNumber(const INDI::WidgetNumber &element, double value)
{
    return std::isfinite(value) && value >= element.getMin() && value <= element.getMax();
}
}

LX200_OnStep_OpenAstroExplorer::LX200_OnStep_OpenAstroExplorer() : WI(this)
{
    setVersion(2, 2);
    setLX200Capability(0);
    SetTelescopeCapability(TELESCOPE_CAN_GOTO | TELESCOPE_CAN_SYNC | TELESCOPE_CAN_ABORT | TELESCOPE_CAN_PARK |
                           TELESCOPE_CAN_HOME_GO | TELESCOPE_CAN_HOME_SET | TELESCOPE_HAS_TIME | TELESCOPE_HAS_LOCATION |
                           TELESCOPE_HAS_TRACK_MODE | TELESCOPE_CAN_CONTROL_TRACK | TELESCOPE_HAS_TRACK_RATE |
                           TELESCOPE_HAS_PIER_SIDE, std::size(RATES));
}

const char *LX200_OnStep_OpenAstroExplorer::getDefaultName()
{
    return "LX200 OnStep OpenAstroExplorer";
}

bool LX200_OnStep_OpenAstroExplorer::initProperties()
{
    if (!LX200Generic::initProperties())
        return false;
    tcpConnection->setDefaultPort(9998);
    setDriverInterface(getDriverInterface() | WEATHER_INTERFACE);
    WI::initProperties("Weather", "Weather");
    addParameter("WEATHER_TEMPERATURE", "Temperature (C)", -40, 85, 15);
    addParameter("WEATHER_HUMIDITY", "Humidity (%)", 0, 100, 15);
    addParameter("WEATHER_BAROMETER", "Pressure (hPa)", 0, 1500, 15);
    addParameter("WEATHER_DEWPOINT", "Dew point (C)", -100, 85, 15);
    // Keep the host read time in the same vector as the inputs for the
    // Ekos capture hook. Only advance it for a complete sample.
    addParameter("OAE_SAMPLE_TIME", "Sample time (Unix s)", 0, 0, 0);
    ParametersNP[4].setMax(4102444800.0);

    for (size_t i = 0; i < std::size(RATES); ++i)
        SlewRateSP[i].fill(std::to_string(i).c_str(), RATES[i], i == 6 ? ISS_ON : ISS_OFF);
    for (auto &axis : TrackRateNP)
    {
        axis.setMin(-1750);
        axis.setMax(1750);
    }
    for (auto &axis : GuideNSNP)
        axis.setMax(32767);
    for (auto &axis : GuideWENP)
        axis.setMax(32767);

    // The controller stores its own park position with :hQ#. Only advertise
    // "Current", since writing an arbitrary RA/DEC to ParkData cannot move it.
    ParkOptionSP.resize(1);
    initMountControls();
    initDiagnostics();
    initHostClock();
    initPolarControls();
    return true;
}

bool LX200_OnStep_OpenAstroExplorer::updateProperties()
{
    if (isConnected())
        ParkSP.reset(); // Wait for the controller's park state on every connection.
    if (!LX200Generic::updateProperties())
        return false;
    if (isConnected())
        resetDiagnostics();
    resetHostClock();
    updateMountControls();
    updatePolarControls();
    if (isConnected())
    {
        status.setState(IPS_IDLE);
        if (!ReadScopeStatus())
            LOG_WARN("Initial position unavailable. Will retry on the next poll.");
    }
    return WI::updateProperties();
}

bool LX200_OnStep_OpenAstroExplorer::Disconnect()
{
    if (moving() || GuideNSNP.getState() == IPS_BUSY || GuideWENP.getState() == IPS_BUSY)
        send(":Q#", true);
    if (polarMoving())
        stopPolar();
    stopManualMotion(IPS_IDLE);
    clearGuiding();
    HomeSP.reset();
    HomeSP.setState(IPS_IDLE);
    gotoActive = false;
    return LX200Generic::Disconnect();
}

void LX200_OnStep_OpenAstroExplorer::getBasicData()
{
    if (isSimulation())
    {
        simulationTime = Clock::now();
        firmware[3].setText("OnStepX simulator");
        firmware[2].setText("10.29g");
        firmware[0].setText("");
        firmware[1].setText("");
        SyncParkStatus(false);
        for (auto &axis : guideRate)
            axis.setValue(0.5);
        guideRate.setState(IPS_OK);
    }
    else
    {
        firmware[0].setText(query(":GVD#").c_str());
        firmware[1].setText(query(":GVT#").c_str());
        firmware[2].setText(query(":GVN#").c_str());
        const auto site = query(":W?#");
        if (site.size() == 1 && site[0] >= '0' && site[0] <= '3')
        {
            const int index = site[0] - '0';
            sites.reset();
            sites[index].setState(ISS_ON);
            sites.setState(IPS_OK);
            readSiteName(index);
        }
        else
            sites.setState(IPS_ALERT);
        if (!sendScopeTime())
        {
            TimeTP.setState(IPS_IDLE);
            TimeTP.apply();
        }
        if (!sendScopeLocation())
        {
            LocationNP.setState(IPS_ALERT);
            LocationNP.apply();
        }
        readSettings();
        readAlignment();
    }
}

bool LX200_OnStep_OpenAstroExplorer::saveConfigItems(FILE *fp)
{
    if (!LX200Generic::saveConfigItems(fp) || !WI::saveConfigItems(fp))
        return false;
    stepSize.save(fp);
    reverse.save(fp);
    clockMode.save(fp);
    clockThreshold.save(fp);
    clockCameras.save(fp);
    for (const auto &axis : polar)
        axis.offset.save(fp);
    return true;
}

IPState LX200_OnStep_OpenAstroExplorer::updateWeather()
{
    // WeatherInterface has its own update timer. Keep the RA motion poll short.
    if (moving() || polarMoving() || GuideNSNP.getState() == IPS_BUSY || GuideWENP.getState() == IPS_BUSY)
        return IPS_BUSY;
    static const char *commands[] = {":GX9A#", ":GX9C#", ":GX9B#", ":GX9E#"};
    double values[] = {15, 45, 1013, 3};
    bool valid = true;
    bool fallback[4] {};
    if (!isSimulation())
    {
        diagnosticDeadline = Clock::now() + std::chrono::seconds(1);
        for (size_t i = 0; i < std::size(commands); ++i)
        {
            if (!readNumber(commands[i], values[i], 0, &fallback[i]))
            {
                valid = false;
                values[i] = NAN;
            }
        }
        diagnosticDeadline.reset();
        if (values[0] < -60 || values[0] > 60)
            values[0] = NAN;
        if (values[2] < 100 || values[2] > 1100)
            values[2] = NAN;
    }
    // Transform::trueRefrac substitutes each missing input independently.
    // A transport failure tells us nothing about the controller's local sensor.
    auto input = [&](int i, const char *unit, const char *standard)
    {
        if (!std::isfinite(values[i]))
            return std::string(fallback[i] ? standard : "Unavailable");
        char text[48];
        snprintf(text, sizeof(text), "%.1f %s (%s)", values[i], unit, isSimulation() ? "simulated" : "BME280");
        return std::string(text);
    };
    airValid = std::isfinite(values[0]) && std::isfinite(values[2]);
    airTemperature = input(0, "C", "10 C (fallback)");
    airPressure = input(2, "hPa", "1010 hPa (fallback)");
    updateRefraction();
    if (!valid || !airValid || values[1] < 0 || values[1] > 100)
        return IPS_ALERT;
    for (size_t i = 0; i < std::size(values); ++i)
        ParametersNP[i].setValue(values[i]);
    ParametersNP[4].setValue(std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count());
    return IPS_OK;
}

void LX200_OnStep_OpenAstroExplorer::TimerHit()
{
    // Keep the user's normal polling period intact, including across aborts.
    INDI::Telescope::TimerHit();
    if (isConnected() && (moving() || polarMoving()))
        SetTimer(FAST_POLL_MS);
}

bool LX200_OnStep_OpenAstroExplorer::ReadScopeStatus()
{
    if (isSimulation())
        simulateMount();
    else if (!readMount())
    {
        if (moving())
        {
            send(":Q#");
            stopManualMotion(IPS_ALERT);
        }
        status.setState(IPS_ALERT);
        status.apply();
        mountError = -1;
        pausedAtHome = false;
        pollDiagnostics();
        return false;
    }
    if (polarMoving())
        pollPolar();
    pollDiagnostics();
    return true;
}

void LX200_OnStep_OpenAstroExplorer::simulateMount()
{
    const auto now = Clock::now();
    const double seconds = std::chrono::duration<double>(now - simulationTime).count();
    simulationTime = now;
    if (moving())
    {
        const double angle = seconds * SIM_RATES[SlewRateSP.findOnSwitchIndex()] / 240.0;
        const char ra = motion[AXIS_RA].direction, dec = motion[AXIS_DE].direction;
        if (ra)
            currentRA = range24(currentRA + (ra == 'w' ? -angle : angle) / 15.0);
        if (dec)
            currentDEC = std::clamp(currentDEC + (dec == 'n' ? angle : -angle), -90.0, 90.0);
        NewRaDec(currentRA, currentDEC);
        refreshMotion(true);
    }
    else if (HomeSP.getState() == IPS_BUSY)
    {
        HomeSP.reset();
        HomeSP.setState(IPS_OK);
        HomeSP.apply();
        currentDEC = m_Location.latitude < 0 ? -90 : 90;
        TrackState = SCOPE_IDLE;
        NewRaDec(currentRA, currentDEC);
    }
    else
    {
        mountSim();
        if (gotoActive && TrackState != SCOPE_SLEWING)
        {
            gotoActive = false;
            if (slewOnly)
            {
                TrackState = SCOPE_IDLE;
                NewRaDec(currentRA, currentDEC);
            }
        }
    }
}

bool LX200_OnStep_OpenAstroExplorer::SetSlewRate(int index)
{
    return index >= 0 && index < static_cast<int>(std::size(RATES)) && send(":R" + std::to_string(index) + "#", true);
}

bool LX200_OnStep_OpenAstroExplorer::moving() const
{
    return motion[AXIS_RA].direction || motion[AXIS_DE].direction;
}

bool LX200_OnStep_OpenAstroExplorer::MoveNS(INDI_DIR_NS dir, TelescopeMotionCommand command)
{
    return move(AXIS_DE, dir == DIRECTION_NORTH ? 'n' : 's', command);
}

bool LX200_OnStep_OpenAstroExplorer::MoveWE(INDI_DIR_WE dir, TelescopeMotionCommand command)
{
    return move(AXIS_RA, dir == DIRECTION_WEST ? 'w' : 'e', command);
}

bool LX200_OnStep_OpenAstroExplorer::move(INDI_EQ_AXIS axis, char direction, TelescopeMotionCommand command)
{
    auto &active = motion[axis];
    if (command == MOTION_STOP)
    {
        active = {};
        return send(std::string(":Q") + direction + "#", true);
    }
    if (ParkSP.findOnSwitchIndex() < 0 || isParked() || TrackState == SCOPE_SLEWING || TrackState == SCOPE_PARKING || polarMoving() ||
            GuideNSNP.getState() == IPS_BUSY || GuideWENP.getState() == IPS_BUSY)
        return false;

    // A different client may have left the controller in custom guide-rate mode.
    if (SlewRateSP.getState() != IPS_OK && !SetSlewRate(SlewRateSP.findOnSwitchIndex()))
        return false;
    if (!send(std::string(":M") + direction + "#", true))
    {
        send(std::string(":Q") + direction + "#", true);
        return false;
    }
    const auto now = Clock::now();
    active = {direction, now, now};
    simulationTime = now;
    SetTimer(FAST_POLL_MS);
    return true;
}

void LX200_OnStep_OpenAstroExplorer::refreshMotion(bool active)
{
    // Ekos holds MOTION_WE until the requested RA displacement. The OAE
    // firmware expires :Mw/:Me/:Mn/:Ms after GUIDE_TIME_LIMIT (10 s).
    // Never restart expired motion, or renew indefinitely after client loss.
    const auto now = Clock::now();
    for (auto &axis : motion)
    {
        if (!axis.direction)
            continue;
        if (!active || now - axis.started >= std::chrono::minutes(2) || now - axis.refreshed >= std::chrono::seconds(9))
        {
            LOG_WARN("Manual motion ended or timed out. Check limits, tracking and selected slew speed.");
            send(":Q#");
            stopManualMotion(IPS_ALERT);
            return;
        }
        if (now - axis.refreshed >= std::chrono::seconds(4))
        {
            if (!send(std::string(":M") + axis.direction + "#", true))
            {
                send(":Q#");
                stopManualMotion(IPS_ALERT);
                return;
            }
            axis.refreshed = now;
        }
    }
}

void LX200_OnStep_OpenAstroExplorer::stopManualMotion(IPState state)
{
    motion = {};
    last_ns_motion = last_we_motion = -1;
    for (auto property : {std::addressof(MovementWESP), std::addressof(MovementNSSP)})
    {
        if (property->getState() != IPS_BUSY)
            continue;
        property->reset();
        property->setState(state);
        property->apply();
    }
}

IPState LX200_OnStep_OpenAstroExplorer::pulse(char direction, uint32_t ms, INDI_EQ_AXIS axis)
{
    if (ms == 0 || ms > 32767 || moving() || TrackState != SCOPE_TRACKING)
        return IPS_ALERT;
    // Capital MG is the acknowledged form. A pulse is never renewed.
    if (!accept(std::string(":MG") + direction + std::to_string(ms) + "#"))
        return IPS_ALERT;
    int &timer = axis == AXIS_RA ? GuideWETID : GuideNSTID;
    if (timer > 0)
        IERmTimer(timer);
    timer = IEAddTimer(ms, axis == AXIS_RA ? guideTimeoutHelperWE : guideTimeoutHelperNS, this);
    return IPS_BUSY;
}

void LX200_OnStep_OpenAstroExplorer::clearGuiding()
{
    if (GuideWETID > 0)
    {
        IERmTimer(GuideWETID);
        guideTimeoutWE();
    }
    if (GuideNSTID > 0)
    {
        IERmTimer(GuideNSTID);
        guideTimeoutNS();
    }
}

bool LX200_OnStep_OpenAstroExplorer::Abort()
{
    const bool stopped = send(":Q#", true);
    stopManualMotion(stopped ? IPS_IDLE : IPS_ALERT);
    clearGuiding();
    gotoActive = false;
    if (HomeSP.getState() == IPS_BUSY)
    {
        HomeSP.reset();
        HomeSP.setState(IPS_IDLE);
        HomeSP.apply();
    }
    return (!polarMoving() || stopPolar()) && stopped;
}

bool LX200_OnStep_OpenAstroExplorer::Park()
{
    if (moving() || polarMoving() || TrackState == SCOPE_SLEWING || !accept(":hP#"))
        return false;
    targetRA = currentRA;
    targetDEC = currentDEC;
    TrackState = SCOPE_PARKING;
    return true;
}

bool LX200_OnStep_OpenAstroExplorer::UnPark()
{
    if (!accept(":hR#"))
        return false;
    SyncParkStatus(false);
    return true;
}

bool LX200_OnStep_OpenAstroExplorer::SetCurrentPark()
{
    return accept(":hQ#");
}

IPState LX200_OnStep_OpenAstroExplorer::ExecuteHomeAction(TelescopeHomeAction action)
{
    if (moving() || polarMoving() || TrackState == SCOPE_SLEWING || TrackState == SCOPE_PARKING)
        return IPS_ALERT;
    if (action == HOME_SET)
        return send(":hF#", true) ? IPS_OK : IPS_ALERT;
    if (action != HOME_GO || !send(":hC#", true))
        return IPS_ALERT;
    RememberTrackState = TrackState;
    TrackState = SCOPE_SLEWING;
    return IPS_BUSY;
}

bool LX200_OnStep_OpenAstroExplorer::SetTrackEnabled(bool enabled)
{
    if (enabled && !SetTrackMode(TrackModeSP.findOnSwitchIndex()))
        return false;
    return accept(enabled ? ":Te#" : ":Td#");
}

bool LX200_OnStep_OpenAstroExplorer::SetTrackMode(uint8_t mode)
{
    static const char *commands[] = {":TQ#", ":TS#", ":TL#", ":TQ#"};
    if (mode >= std::size(commands) || !send(commands[mode], true))
        return false;
    if (mode == TRACK_CUSTOM)
        return SetTrackRate(TrackRateNP[AXIS_RA].getValue(), TrackRateNP[AXIS_DE].getValue());
    return accept(":SXTR,0#") && accept(":SXTD,0#");
}

bool LX200_OnStep_OpenAstroExplorer::SetTrackRate(double raRate, double decRate)
{
    if (!validNumber(TrackRateNP[AXIS_RA], raRate) || !validNumber(TrackRateNP[AXIS_DE], decRate))
        return false;
    // INDI supplies total hour-angle rate per SI second. OnStepX subtracts
    // an RA offset and adds a Dec offset, both per sidereal second.
    const double factor = 15.0 / TRACKRATE_SIDEREAL;
    return accept(":SXTR," + std::to_string(15.0 - raRate * factor) + "#") &&
           accept(":SXTD," + std::to_string(decRate * factor) + "#");
}

void LX200_OnStep_OpenAstroExplorer::initMountControls()
{
    const auto device = getDeviceName();
    for (int i = 0; i < 4; ++i)
        sites[i].fill(("Site " + std::to_string(i + 1)).c_str(), "", i ? ISS_OFF : ISS_ON);
    sites.fill(device, "Sites", "Stored site", SITE_TAB, IP_RW, ISR_1OFMANY, 0, IPS_IDLE);
    siteName[0].fill("Name", "Name", "");
    siteName.fill(device, "Site Name", "Site name", SITE_TAB, IP_RW, 0, IPS_IDLE);
    firmware[0].fill("Date", "Build date", "");
    firmware[1].fill("Time", "Build time", "");
    firmware[2].fill("Number", "Version", "");
    firmware[3].fill("Name", "Product", "");
    firmware.fill(device, "Firmware Info", "Controller", "Mount Health", IP_RO, 0, IPS_OK);
    status[0].fill(":GU# return", "Status flags", "");
    status[1].fill("Tracking", "Mount", "");
    status[2].fill("Park", "Park", "");
    status[3].fill("Error", "Error", "");
    status.fill(device, "OnStep Status", "Status", "Mount Health", IP_RO, 0, IPS_IDLE);

    guideRate[0].fill("GUIDE_RATE_WE", "W/E", "%.2f", 0, 1, 0.25, 0);
    guideRate[1].fill("GUIDE_RATE_NS", "N/S", "%.2f", 0, 1, 0.25, 0);
    guideRate.fill(device, "GUIDE_RATE", "Guide rate (sidereal)", MOTION_TAB, IP_RO, 0, IPS_IDLE);
    backlash[0].fill("Backlash DEC", "Dec", "%.0f", 0, 3600, 1, 0);
    backlash[1].fill("Backlash RA", "RA", "%.0f", 0, 3600, 1, 0);
    backlash.fill(device, "Backlash", "Backlash (arcsec)", MOTION_TAB, IP_RW, 0, IPS_IDLE);
    elevationLimits[0].fill("minAlt", "Horizon", "%.0f", -30, 30, 1, 0);
    elevationLimits[1].fill("maxAlt", "Overhead", "%.0f", 60, 90, 1, 90);
    elevationLimits.fill(device, "Slew elevation Limit", "Elevation limits (deg)", MOTION_TAB, IP_RW, 0, IPS_IDLE);
    meridianLimits[0].fill("East", "East", "%.0f", -180, 180, 1, 0);
    meridianLimits[1].fill("West", "West", "%.0f", -180, 180, 1, 0);
    meridianLimits.fill(device, "Minutes Past Meridian", "Minutes past meridian", "Meridian Flip", IP_RW, 0, IPS_IDLE);

    autoFlip[0].fill("1", "Off", ISS_ON);
    autoFlip[1].fill("2", "On", ISS_OFF);
    autoFlip.fill(device, "AutoFlip", "OnStepX automatic flip", "Meridian Flip", IP_RW, ISR_1OFMANY, 0, IPS_IDLE);
    flipMode[0].fill("DIRECT", "Direct", ISS_OFF);
    flipMode[1].fill("VISIT", "Visit home", ISS_ON);
    flipMode[2].fill("PAUSE", "Pause at home", ISS_OFF);
    flipMode.fill(device, "OAE_FLIP_MODE", "Flip path", "Meridian Flip", IP_RW, ISR_1OFMANY, 0, IPS_IDLE);
    flipResume[0].fill("RESUME", "Continue from home", ISS_OFF);
    flipResume.fill(device, "OAE_FLIP_RESUME", "Paused flip", "Meridian Flip", IP_RW, ISR_ATMOST1, 0, IPS_IDLE);
    preferredPier[0].fill("1", "West", ISS_OFF);
    preferredPier[1].fill("2", "East", ISS_OFF);
    preferredPier[2].fill("3", "Best", ISS_ON);
    preferredPier[3].fill("4", "Auto", ISS_OFF);
    preferredPier.fill(device, "Preferred Pier Side", "Preferred pier side", "Meridian Flip", IP_RW, ISR_1OFMANY, 0, IPS_IDLE);
    compensation[0].fill("1", "Model + refraction", ISS_OFF);
    compensation[1].fill("2", "Refraction", ISS_OFF);
    compensation[2].fill("3", "Off", ISS_ON);
    compensation.fill(device, "Compensation", "Tracking compensation", "Refraction", IP_RW, ISR_1OFMANY, 0, IPS_IDLE);
    trackAxes[0].fill("1", "RA", ISS_ON);
    trackAxes[1].fill("2", "RA and Dec", ISS_OFF);
    trackAxes.fill(device, "Multi-Axis", "Compensated axes", "Refraction", IP_RW, ISR_1OFMANY, 0, IPS_IDLE);
    frequency[0].fill("1", "Slower", ISS_OFF);
    frequency[1].fill("2", "Faster", ISS_OFF);
    frequency[2].fill("3", "Reset", ISS_OFF);
    frequency.fill(device, "FrequencyAdjust", "Sidereal clock", MOTION_TAB, IP_RW, ISR_ATMOST1, 0, IPS_IDLE);

    for (int i = 0; i < 9; ++i)
    {
        const auto count = std::to_string(i + 1);
        alignStars[i].fill(count.c_str(), count.c_str(), i == 2 ? ISS_ON : ISS_OFF);
    }
    alignStars.fill(device, "AlignStars", "Number of stars", "Star Alignment", IP_RW, ISR_1OFMANY, 0, IPS_IDLE);
    alignAction[0].fill("0", "Start at home", ISS_OFF);
    alignAction[1].fill("1", "Accept star", ISS_OFF);
    alignAction.fill(device, "NewAlignStar", "Pointing model", "Star Alignment", IP_RW, ISR_ATMOST1, 0, IPS_IDLE);
    alignWrite[0].fill("0", "Save model", ISS_OFF);
    alignWrite.fill(device, "NewAlignStar2", "Controller memory", "Star Alignment", IP_RW, ISR_ATMOST1, 0, IPS_IDLE);
    alignRefine[0].fill("1", "Clear polar terms and slew", ISS_OFF);
    alignRefine.fill(device, "AlignMP", "Manual refinement", "Star Alignment", IP_RW, ISR_ATMOST1, 0, IPS_IDLE);
    alignStatus[0].fill("5", "Maximum stars", "");
    alignStatus[1].fill("6", "Current star", "");
    alignStatus[2].fill("7", "Requested stars", "");
    alignStatus.fill(device, "Align Process", "Progress", "Star Alignment", IP_RO, 0, IPS_IDLE);
    alignError[0].fill("0", "Altitude", "");
    alignError[1].fill("1", "Azimuth", "");
    alignError.fill(device, "Align OnStep results", "Model error (arcsec)", "Star Alignment", IP_RO, 0, IPS_IDLE);
}

void LX200_OnStep_OpenAstroExplorer::updateMountControls()
{
    INDI::Property properties[] = {firmware, status, sites, siteName, ParkOptionSP, guideRate, backlash, elevationLimits,
        health, mountSettings, lastRejection, refreshDiagnostics, motorLights, motorStatus,
        clockMode, clockThreshold, clockCameras, clockSync, clockOffset, clockStatus,
        meridianLimits, autoFlip, flipMode, flipResume, preferredPier, flipStatus, compensation, trackAxes, refraction, frequency, alignStars,
        alignAction, alignWrite, alignRefine, alignStatus, alignError};
    for (auto &property : properties)
    {
        if (isConnected())
            defineProperty(property);
        else
            deleteProperty(property);
    }
}

void LX200_OnStep_OpenAstroExplorer::readSiteName(int index)
{
    const auto value = query(std::string(":G") + "MNOP"[index] + "#");
    siteName[0].setText(value.c_str());
    siteName.setState(value.empty() ? IPS_ALERT : IPS_OK);
}

void LX200_OnStep_OpenAstroExplorer::readSettings()
{
    auto readPair = [this](INDI::PropertyNumber &property, const char *first, const char *second, char suffix = 0)
    {
        double a, b;
        if (readNumber(first, a, suffix) && readNumber(second, b, suffix))
        {
            property[0].setValue(a);
            property[1].setValue(b);
            property.setState(IPS_OK);
        }
        else
            property.setState(IPS_ALERT);
    };
    readPair(backlash, ":%BD#", ":%BR#");
    readPair(elevationLimits, ":Gh#", ":Go#", '*');
    const auto side = query(":GX96#");
    const auto index = std::string("WEBA").find(side);
    if (side.size() == 1 && index != std::string::npos)
    {
        preferredPier.reset();
        preferredPier[index].setState(ISS_ON);
        preferredPier.setState(IPS_OK);
    }
    else
        preferredPier.setState(IPS_ALERT);
}

void LX200_OnStep_OpenAstroExplorer::readAlignment()
{
    const auto state = query(":A?#");
    alignError.setState(IPS_IDLE);
    alignError[0].setText("");
    alignError[1].setText("");
    if (state.size() != 3 || state[0] < '1' || state[0] > '9' || state[1] < '0' || state[1] > ':' ||
            state[2] < '0' || state[2] > '9')
    {
        alignStatus.setState(IPS_ALERT);
        return;
    }
    for (int i = 0; i < 3; ++i)
        alignStatus[i].setText(std::to_string(state[i] - '0').c_str());
    alignStatus.setState(state[1] <= state[2] && state[2] != '0' ? IPS_BUSY : IPS_OK);
    if (state[2] >= '2' && state[1] > state[2])
    {
        const auto altitude = query(":GX02#"), azimuth = query(":GX03#");
        alignError[0].setText(altitude.c_str());
        alignError[1].setText(azimuth.c_str());
        alignError.setState(altitude.empty() || azimuth.empty() ? IPS_ALERT : IPS_OK);
    }
}

bool LX200_OnStep_OpenAstroExplorer::ISNewText(const char *dev, const char *name, char *texts[], char *names[], int n)
{
    if (!dev || strcmp(dev, getDeviceName()))
        return false;
    if (TimeTP.isNameMatch(name))
        return receiveTime(dev, name, texts, names, n);
    if (isConnected() && clockCameras.isNameMatch(name))
    {
        const bool ok = clockCameras.update(texts, names, n);
        if (ok)
        {
            monitorCameras();
            saveConfig(true, name);
        }
        clockCameras.setState(ok ? IPS_OK : IPS_ALERT);
        clockCameras.apply();
        return ok;
    }
    if (isConnected() && siteName.isNameMatch(name))
    {
        const int index = sites.findOnSwitchIndex();
        const bool ok = n == 1 && siteName[0].isNameMatch(names[0]) && index >= 0 && texts[0] &&
                        strlen(texts[0]) <= 15 && !strpbrk(texts[0], "#:\r\n") &&
                        accept(std::string(":S") + "MNOP"[index] + texts[0] + "#");
        if (ok)
            siteName[0].setText(texts[0]);
        siteName.setState(ok ? IPS_OK : IPS_ALERT);
        siteName.apply();
        return ok;
    }
    return INDI::Telescope::ISNewText(dev, name, texts, names, n);
}

bool LX200_OnStep_OpenAstroExplorer::changeSetting(INDI::PropertyNumber &property, const char *first, const char *second,
        double values[], char *names[], int n)
{
    const char *commands[] = { first, second };
    bool ok = n > 0 && n <= 2;
    for (int i = 0; ok && i < n; ++i)
    {
        auto item = property.findWidgetByName(names[i]);
        ok = item && validNumber(*item, values[i]) && std::trunc(values[i]) == values[i];
    }
    for (int i = 0; ok && i < n; ++i)
    {
        const int index = property[0].isNameMatch(names[i]) ? 0 : 1;
        ok = accept(commands[index] + std::to_string(static_cast<int>(values[i])) + "#");
        if (ok)
            property[index].setValue(values[i]);
    }
    property.setState(ok ? IPS_OK : IPS_ALERT);
    property.apply();
    return ok;
}

bool LX200_OnStep_OpenAstroExplorer::ISNewNumber(const char *dev, const char *name, double values[], char *names[], int n)
{
    if (!dev || strcmp(dev, getDeviceName()))
        return false;
    if (LocationNP.isNameMatch(name) && (IUFindIndex("LAT", names, n) < 0 ||
            IUFindIndex("LONG", names, n) < 0 || IUFindIndex("ELEV", names, n) < 0))
    {
        LocationNP.setState(IPS_ALERT);
        LocationNP.apply();
        return false;
    }
    if (isConnected())
    {
        for (auto property : {std::addressof(stepSize), std::addressof(clockThreshold),
                              std::addressof(polar[0].offset), std::addressof(polar[1].offset)})
        {
            if (!property->isNameMatch(name))
                continue;
            const bool ok = n == 1 && (*property)[0].isNameMatch(names[0]) && validNumber((*property)[0], values[0]) &&
                            (!stepSize.isNameMatch(name) || std::trunc(values[0]) == values[0]);
            if (ok)
                (*property)[0].setValue(values[0]);
            property->setState(ok ? IPS_OK : IPS_ALERT);
            property->apply();
            if (ok && (stepSize.isNameMatch(name) || clockThreshold.isNameMatch(name)))
                saveConfig(true, name);
            return ok;
        }
        if (backlash.isNameMatch(name))
            return changeSetting(backlash, ":$BD", ":$BR", values, names, n);
        if (elevationLimits.isNameMatch(name))
            return changeSetting(elevationLimits, ":Sh", ":So", values, names, n);
        if (meridianLimits.isNameMatch(name))
        {
            const bool ok = changeSetting(meridianLimits, ":SXE9,", ":SXEA,", values, names, n);
            nextDiagnostics = {};
            return ok;
        }
        if (GuideNSNP.isNameMatch(name) || GuideWENP.isNameMatch(name))
        {
            auto &guide = GuideNSNP.isNameMatch(name) ? GuideNSNP : GuideWENP;
            for (int i = 0; i < n; ++i)
            {
                auto element = guide.findWidgetByName(names[i]);
                if (!element || !validNumber(*element, values[i]))
                {
                    guide.setState(IPS_ALERT);
                    guide.apply();
                    return false;
                }
            }
            // One-element updates must not replay a previous pulse in the
            // opposite direction, even if the earlier request was rejected.
            guide[0].setValue(0);
            guide[1].setValue(0);
            return GI::processNumber(dev, name, values, names, n);
        }
        if (WI::processNumber(dev, name, values, names, n))
            return true;
    }
    // Let Telescope publish BUSY, TARGET_EOD_COORD and completion in the
    // same order as other INDI mounts.
    return INDI::Telescope::ISNewNumber(dev, name, values, names, n);
}

bool LX200_OnStep_OpenAstroExplorer::ISNewSwitch(const char *dev, const char *name, ISState *states, char *names[], int n)
{
    if (!dev || strcmp(dev, getDeviceName()))
        return false;
    if (isConnected())
    {
        if (ParkSP.isNameMatch(name) && ParkSP.findOnSwitchIndex() < 0)
        {
            LOG_WARN("Waiting for the controller to report its park state.");
            ParkSP.setState(IPS_ALERT);
            ParkSP.apply();
            return false;
        }
        if (polarSwitch(name, states, names, n) || WI::processSwitch(dev, name, states, names, n))
            return true;

        auto select = [&](INDI::PropertySwitch &property, auto execute)
        {
            const int previous = property.findOnSwitchIndex();
            const bool valid = property.update(states, names, n);
            const int button = property.findOnSwitchIndex();
            const bool momentary = property.getRule() == ISR_ATMOST1;
            const bool ok = valid && (button < 0 ? momentary : execute(button));
            if (momentary || !ok)
            {
                property.reset();
                if (!momentary && previous >= 0)
                    property[previous].setState(ISS_ON);
            }
            property.setState(ok ? IPS_OK : IPS_ALERT);
            property.apply();
            return ok;
        };

        if (clockMode.isNameMatch(name))
        {
            const bool ok = select(clockMode, [](int) { return true; });
            if (ok)
                saveConfig(true, name);
            return ok;
        }
        if (clockSync.isNameMatch(name))
            return select(clockSync, [&](int) { return syncHostClock(true); });
        if (sites.isNameMatch(name))
            return select(sites, [&](int i)
            {
                if (moving() || TrackState == SCOPE_SLEWING || TrackState == SCOPE_PARKING ||
                        !send(":W" + std::to_string(i) + "#", true))
                    return false;
                if (!isSimulation())
                {
                    readSiteName(i);
                    siteName.apply();
                    sendScopeLocation();
                    sendScopeTime();
                }
                return true;
            });
        if (refreshDiagnostics.isNameMatch(name))
            return select(refreshDiagnostics, [&](int)
            {
                if (moving() || polarMoving() || GuideNSNP.getState() == IPS_BUSY || GuideWENP.getState() == IPS_BUSY)
                    return false;
                nextDiagnostics = {};
                return ReadScopeStatus();
            });
        if (autoFlip.isNameMatch(name))
            return select(autoFlip, [&](int i)
            {
                if (!accept(i ? ":SX95,1#" : ":SX95,0#"))
                    return false;
                if (i)
                    LOG_WARN("OnStepX automatic flip enabled. Disable Ekos automatic flips to avoid competing commands.");
                nextDiagnostics = {};
                return true;
            });
        if (flipMode.isNameMatch(name))
            return select(flipMode, [&](int i)
            {
                if (mountError < 0 || pausedAtHome || TrackState == SCOPE_SLEWING || TrackState == SCOPE_PARKING)
                    return false;
                if (!hasNewStatus)
                {
                    if (i == 0)
                    {
                        LOG_WARN("Direct flips require OnStepX 10.29g on this mount.");
                        return false;
                    }
                    return accept(i == 2 ? ":SX98,1#" : ":SX98,0#");
                }
                return accept(":SX94," + std::to_string(i) + "#");
            });
        if (flipResume.isNameMatch(name))
            return select(flipResume, [&](int)
            {
                if (!pausedAtHome || !accept(":SX99,1#"))
                    return false;
                pausedAtHome = false;
                return true;
            });
        if (preferredPier.isNameMatch(name))
            return select(preferredPier, [&](int i) { return accept(std::string(":SX96,") + "WEBA"[i] + "#"); });
        if (compensation.isNameMatch(name))
            return select(compensation, [&](int i)
            {
                return accept(i == 2 ? ":Tn#" : i ? ":Tr#" : ":To#") &&
                       (i == 2 || trackAxes.findOnSwitchIndex() != 1 || accept(":T2#"));
            });
        if (trackAxes.isNameMatch(name))
            return select(trackAxes, [&](int i)
            {
                // OnStepX ignores T1/T2 while compensation is off. Retain
                // the selected axes for the next Tr/To command instead.
                return compensation.findOnSwitchIndex() == 2 || accept(i ? ":T2#" : ":T1#");
            });
        if (frequency.isNameMatch(name))
            return select(frequency, [&](int i) { return send(i == 2 ? ":TR#" : i ? ":T+#" : ":T-#", true); });
        if (alignStars.isNameMatch(name))
            return select(alignStars, [](int) { return true; });
        if (alignWrite.isNameMatch(name))
            return select(alignWrite, [&](int) { return accept(":AW#"); });
        if (alignRefine.isNameMatch(name))
            return select(alignRefine, [&](int)
            {
                if (moving() || polarMoving() || TrackState != SCOPE_TRACKING ||
                        (!isSimulation() && query(":MP#", Reply::Byte) != "0"))
                    return false;
                targetRA = currentRA;
                targetDEC = currentDEC;
                RememberTrackState = TrackState;
                TrackState = SCOPE_SLEWING;
                alignError.setState(IPS_IDLE);
                alignError.apply();
                return true;
            });
        if (alignAction.isNameMatch(name))
            return select(alignAction, [&](int i)
            {
                if (isParked() || moving() || TrackState == SCOPE_SLEWING || TrackState == SCOPE_PARKING)
                    return false;
                if (!accept(i ? ":A+#" : ":A" + std::to_string(alignStars.findOnSwitchIndex() + 1) + "#"))
                    return false;
                if (!isSimulation())
                {
                    readAlignment();
                    alignStatus.apply();
                    alignError.apply();
                }
                return true;
            });
    }
    return INDI::Telescope::ISNewSwitch(dev, name, states, names, n);
}
