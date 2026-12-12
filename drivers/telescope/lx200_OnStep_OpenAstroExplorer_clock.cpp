/*
    OpenAstroExplorer with OnStepX
    Copyright (C) 2026 Danny Nguyen

    SPDX-License-Identifier: LGPL-2.1-or-later
*/

#include "lx200_OnStep_OpenAstroExplorer.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <ctime>
#ifdef __linux__
#include <sys/timex.h>
#endif

namespace
{
using namespace std::chrono;
constexpr auto GROUP = "Mount Health";
constexpr const char *EXPOSURES[] = {"CCD_EXPOSURE", "GUIDER_EXPOSURE", "CCD_VIDEO_STREAM"};

// The base telescope parser accepts trailing text and normalizes invalid dates.
// Require an unambiguous calendar date before treating a client as a time source.
std::optional<system_clock::time_point> parseUTC(const char *utc)
{
    if (!utc || strlen(utc) > 30)
        return {};
    std::tm date {};
    const char *end = strptime(utc, "%Y-%m-%dT%H:%M:%S", &date);
    if (!end || end != utc + 19 || date.tm_year < 121 || date.tm_year > 220)
        return {};
    const auto epoch = timegm(&date);
    char normalized[24];
    if (epoch == -1 || !strftime(normalized, sizeof(normalized), "%Y-%m-%dT%H:%M:%S", &date) ||
            strncmp(normalized, utc, 19))
        return {};

    long fraction = 0;
    if (*end == '.')
    {
        ++end;
        if (*end < '0' || *end > '9')
            return {};
        for (long scale = 100000000; *end >= '0' && *end <= '9'; ++end, scale /= 10)
            fraction += (*end - '0') * scale;
    }
    if (*end && strcmp(end, "Z"))
        return {};
    return system_clock::from_time_t(epoch) + duration_cast<system_clock::duration>(nanoseconds(fraction));
}

bool validOffset(const char *value)
{
    if (!value || !*value)
        return false;
    char *end = nullptr;
    const double offset = strtod(value, &end);
    return !*end && std::isfinite(offset) && std::abs(offset) <= 14;
}
}

void LX200_OnStep_OpenAstroExplorer::initHostClock()
{
    const char *device = getDeviceName();
    clockMode[0].fill("OFF", "Off", ISS_OFF);
    clockMode[1].fill("ONCE", "Once per connection", ISS_ON);
    clockMode[2].fill("ALWAYS", "Every update", ISS_OFF);
    clockMode.fill(device, "OAE_CLOCK_MODE", "Linux clock sync", GROUP, IP_RW, ISR_1OFMANY, 0, IPS_IDLE);
    clockMode.load();
    clockThreshold[0].fill("SECONDS", "Tolerance (s)", "%.1f", 0, 300, 0.5, 2);
    clockThreshold.fill(device, "OAE_CLOCK_THRESHOLD", "Clock tolerance", GROUP, IP_RW, 0, IPS_IDLE);
    clockThreshold.load();
    clockCameras[0].fill("MAIN", "Imaging camera", "GPhoto CCD");
    clockCameras[1].fill("GUIDE", "Guide camera", "V4L2 CCD");
    clockCameras.fill(device, "OAE_CLOCK_CAMERAS", "Watch exposures", GROUP, IP_RW, 0, IPS_IDLE);
    clockCameras.load();
    clockSync[0].fill("SYNC", "Sync now", ISS_OFF);
    clockSync.fill(device, "OAE_CLOCK_SYNC", "Linux clock", GROUP, IP_RW, ISR_ATMOST1, 0, IPS_IDLE);
    clockOffset[0].fill("SECONDS", "Client minus host (s)", "%.3f", -1e10, 1e10, 0, 0);
    clockOffset.fill(device, "OAE_CLOCK_OFFSET", "Measured difference", GROUP, IP_RO, 0, IPS_IDLE);
    clockStatus[0].fill("RESULT", "Result", "");
    clockStatus[1].fill("CLIENT", "Client UTC", "");
    clockStatus[2].fill("LAST_SYNC", "Last sync UTC", "");
    clockStatus.fill(device, "OAE_CLOCK_STATUS", "Linux clock status", GROUP, IP_RO, 0, IPS_IDLE);
}

void LX200_OnStep_OpenAstroExplorer::resetHostClock()
{
    clientUTC.reset();
    clockChecked = false;
    busyExposures.clear();
    clockSync.reset();
    clockSync.setState(IPS_IDLE);
    clockOffset[0].setValue(0);
    clockOffset.setState(IPS_IDLE);
    clockStatus[0].setText("Waiting for client UTC");
    clockStatus[1].setText("");
    clockStatus[2].setText("");
    clockStatus.setState(IPS_IDLE);
    if (isConnected())
        monitorCameras();
}

void LX200_OnStep_OpenAstroExplorer::monitorCameras()
{
    // Editing the guide camera must not clear an active primary exposure.
    for (auto it = busyExposures.begin(); it != busyExposures.end();)
    {
        if (it->first != clockCameras[0].getText() && it->first != clockCameras[1].getText())
            it = busyExposures.erase(it);
        else
            ++it;
    }
    for (auto &camera : clockCameras)
        for (const auto *property : EXPOSURES)
            IDSnoopDevice(camera.getText(), property);
}

bool LX200_OnStep_OpenAstroExplorer::ISSnoopDevice(XMLEle *root)
{
    const char *device = findXMLAttValu(root, "device");
    const char *name = findXMLAttValu(root, "name");
    if (!device)
        return false;
    if (!name)
    {
        if (strcmp(tagXMLEle(root), "delProperty"))
            return false;
        for (const auto *property : EXPOSURES)
            busyExposures.erase({device, property});
        return true;
    }
    if (isConnected() && (!strcmp(device, clockCameras[0].getText()) || !strcmp(device, clockCameras[1].getText())) &&
            std::find(std::begin(EXPOSURES), std::end(EXPOSURES), std::string(name)) != std::end(EXPOSURES))
    {
        const char *state = findXMLAttValu(root, "state");
        if (state && !strcmp(state, "Busy"))
            busyExposures.emplace(device, name);
        else if (state || !strcmp(tagXMLEle(root), "delProperty"))
            busyExposures.erase({device, name});
        return true;
    }
    return INDI::Telescope::ISSnoopDevice(root);
}

bool LX200_OnStep_OpenAstroExplorer::receiveTime(const char *dev, const char *name, char *texts[], char *names[], int n)
{
    if (!isConnected() || isConfigLoading())
        return false;
    const auto received = Clock::now();
    const int utc = IUFindIndex("UTC", names, n);
    const int offset = IUFindIndex("OFFSET", names, n);
    clientUTC.reset();
    clockStatus[1].setText("");
    const auto sample = utc < 0 ? std::nullopt : parseUTC(texts[utc]);
    if (n != 2 || !sample || offset < 0 || !validOffset(texts[offset]))
    {
        TimeTP.setState(IPS_ALERT);
        TimeTP.apply();
        return clockResult(IPS_ALERT, "Invalid client time");
    }

    // Keep the controller's TIME_UTC result independent of host permissions.
    // Never use controller readback, saved configuration or snooped GPS time.
    if (!INDI::Telescope::ISNewText(dev, name, texts, names, n))
        return clockResult(IPS_ALERT, "Mount rejected client time");
    if (!isSimulation())
        clientUTC = sample;
    receivedAt = received;
    clockStatus[1].setText(texts[utc]);
    syncHostClock(false);
    return true;
}

bool LX200_OnStep_OpenAstroExplorer::clockResult(IPState state, const std::string &message)
{
    clockStatus[0].setText(message.c_str());
    clockStatus.setState(state);
    clockStatus.apply();
    return state == IPS_OK;
}

bool LX200_OnStep_OpenAstroExplorer::syncHostClock(bool manual)
{
#ifdef __linux__
    using namespace std::chrono;
    if (isConfigLoading())
        return false;
    if (isSimulation())
        return clockResult(IPS_IDLE, "Simulation");
    if (!clientUTC || Clock::now() - receivedAt > minutes(2))
        return clockResult(IPS_ALERT, "Send fresh client UTC");

    // modes=0 is a read-only query. Only step a clock the kernel explicitly
    // reports as unsynchronized. Never stop the system's time service.
    struct timex kernel {};
    if (adjtimex(&kernel) < 0)
        return clockResult(IPS_ALERT, "Cannot read kernel clock status");
    const auto target = *clientUTC + (Clock::now() - receivedAt);
    const auto host = system_clock::from_time_t(kernel.time.tv_sec) +
                      nanoseconds(kernel.time.tv_usec * ((kernel.status & STA_NANO) ? 1LL : 1000LL));
    const double delta = duration<double>(target - host).count();
    clockOffset[0].setValue(delta);
    clockOffset.setState(IPS_OK);
    clockOffset.apply();

    if (clockMode.findOnSwitchIndex() <= 0)
        return clockResult(IPS_IDLE, "Disabled");
    if (!(kernel.status & STA_UNSYNC))
        return clockResult(IPS_OK, "System already synchronized");
    if (!manual && clockMode[1].getState() == ISS_ON && clockChecked)
        return clockResult(IPS_OK, "Already checked this connection");
    if (std::abs(delta) <= clockThreshold[0].getValue())
    {
        clockChecked = true;
        return clockResult(IPS_OK, "Within tolerance");
    }
    if (std::abs(delta) > 366 * 86400)
        return clockResult(IPS_ALERT, "Difference exceeds one year");
    if (!manual && std::abs(delta) > 3600)
        return clockResult(IPS_ALERT, "Verify client UTC, then use Sync now");
    if (mountError < 0 || moving() || polarMoving() || gotoActive || pausedAtHome ||
            TrackState == SCOPE_SLEWING || TrackState == SCOPE_PARKING || HomeSP.getState() == IPS_BUSY ||
            GuideNSNP.getState() == IPS_BUSY || GuideWENP.getState() == IPS_BUSY || !busyExposures.empty())
        return clockResult(IPS_ALERT, "Mount or camera busy, retry when idle");

    const auto whole = time_point_cast<seconds>(target);
    const timespec value {system_clock::to_time_t(whole), static_cast<long>(duration_cast<nanoseconds>(target - whole).count())};
    if (clock_settime(CLOCK_REALTIME, &value) != 0)
        return clockResult(IPS_ALERT, errno == EPERM ? "Missing CAP_SYS_TIME" : strerror(errno));

    clockChecked = true;
    std::tm utc {};
    gmtime_r(&value.tv_sec, &utc);
    char stamp[24];
    strftime(stamp, sizeof(stamp), "%Y-%m-%dT%H:%M:%SZ", &utc);
    clockStatus[2].setText(stamp);
    LOGF_INFO("Linux clock synchronized to %s (correction %+.3f s).", stamp, delta);
    return clockResult(IPS_OK, "Synchronized");
#else
    (void)manual;
    return clockResult(IPS_IDLE, "Requires Linux");
#endif
}
