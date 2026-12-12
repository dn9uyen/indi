/*
    OpenAstroExplorer with OnStepX
    Copyright (C) 2003-2026 Jasem Mutlaq (mutlaqja@ikarustech.com)
    Copyright (C) 2026 Danny Nguyen

    SPDX-License-Identifier: LGPL-2.1-or-later
*/

#pragma once

#include "lx200generic.h"
#include "indiweatherinterface.h"

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>
#include <set>
#include <string>

class LX200_OnStep_OpenAstroExplorer final : public LX200Generic, public INDI::WeatherInterface
{
    public:
        LX200_OnStep_OpenAstroExplorer();
        const char *getDefaultName() override;
        bool initProperties() override;
        bool updateProperties() override;
        bool Handshake() override;
        bool Disconnect() override;
        bool ReadScopeStatus() override;
        bool ISNewNumber(const char *dev, const char *name, double values[], char *names[], int n) override;
        bool ISNewSwitch(const char *dev, const char *name, ISState *states, char *names[], int n) override;
        bool ISNewText(const char *dev, const char *name, char *texts[], char *names[], int n) override;
        bool ISSnoopDevice(XMLEle *root) override;

    private:
        using Clock = std::chrono::steady_clock;
        static constexpr int FAST_POLL_MS = 200;

        void getBasicData() override;
        bool saveConfigItems(FILE *fp) override;
        IPState updateWeather() override;
        bool updateTime(ln_date *utc, double offset) override;
        bool updateLocation(double latitude, double longitude, double elevation) override;
        bool sendScopeTime() override;
        bool sendScopeLocation() override;

        // A disabled driver returns a single zero instead of a status frame.
        enum class Reply { None, Byte, Frame, Motor };
        bool exchange(const std::string &command, Reply format, std::string &response);
        std::string query(const std::string &command, Reply format = Reply::Frame);
        bool accept(const std::string &command);
        bool send(const std::string &command, bool checkError = false);
        bool readNumber(const std::string &command, double &value, char suffix = 0, bool *reportedNaN = nullptr);

        bool Goto(double ra, double dec) override;
        bool Sync(double ra, double dec) override;
        bool setTarget(double ra, double dec);
        bool Park() override;
        bool UnPark() override;
        bool SetCurrentPark() override;
        IPState ExecuteHomeAction(TelescopeHomeAction action) override;
        bool SetTrackEnabled(bool enabled) override;
        bool SetTrackMode(uint8_t mode) override;
        bool SetTrackRate(double raRate, double decRate) override;
        bool SetSlewRate(int index) override;
        bool Abort() override;

        bool MoveNS(INDI_DIR_NS dir, TelescopeMotionCommand command) override;
        bool MoveWE(INDI_DIR_WE dir, TelescopeMotionCommand command) override;
        IPState GuideNorth(uint32_t ms) override { return pulse('n', ms, AXIS_DE); }
        IPState GuideSouth(uint32_t ms) override { return pulse('s', ms, AXIS_DE); }
        IPState GuideWest(uint32_t ms) override { return pulse('w', ms, AXIS_RA); }
        IPState GuideEast(uint32_t ms) override { return pulse('e', ms, AXIS_RA); }
        IPState pulse(char direction, uint32_t ms, INDI_EQ_AXIS axis);
        void clearGuiding();
        struct Motion
        {
            char direction {0};
            Clock::time_point started {};
            Clock::time_point refreshed {};
        };
        std::array<Motion, 2> motion {};
        bool moving() const;
        bool move(INDI_EQ_AXIS axis, char direction, TelescopeMotionCommand command);
        void stopManualMotion(IPState state);
        void refreshMotion(bool active);
        void TimerHit() override;
        void simulateMount();
        Clock::time_point simulationTime {};
        bool readMount();
        bool slewOnly {false};
        bool gotoActive {false};

        void initMountControls();
        void updateMountControls();
        void readSettings();
        void readMeridianLimits();
        void readSiteName(int index);
        bool changeSetting(INDI::PropertyNumber &property, const char *first, const char *second,
                           double values[], char *names[], int n);
        void readAlignment();
        INDI::PropertyText firmware {4};
        INDI::PropertyText status {4};
        INDI::PropertySwitch sites {4};
        INDI::PropertyText siteName {1};
        INDI::PropertyNumber guideRate {2};
        INDI::PropertyNumber backlash {2};
        INDI::PropertyNumber elevationLimits {2};
        INDI::PropertyNumber meridianLimits {2};
        INDI::PropertySwitch autoFlip {2};
        INDI::PropertySwitch flipMode {3};
        INDI::PropertySwitch flipResume {1};
        INDI::PropertySwitch preferredPier {4};
        INDI::PropertySwitch compensation {3};
        INDI::PropertySwitch trackAxes {2};
        INDI::PropertySwitch frequency {3};
        INDI::PropertySwitch alignStars {9};
        INDI::PropertySwitch alignAction {2};
        INDI::PropertySwitch alignWrite {1};
        INDI::PropertySwitch alignRefine {1};
        INDI::PropertyText alignStatus {3};
        INDI::PropertyText alignError {2};

        void initDiagnostics();
        void resetDiagnostics();
        void pollDiagnostics();
        void readMotors();
        void readLimits();
        void updateHealth();
        void updateMeridian(bool sample);
        void updateRefraction();
        void rejected(const std::string &command, const std::string &reason);
        INDI::PropertyText health {6};
        INDI::PropertyText mountSettings {4};
        INDI::PropertyText lastRejection {2};
        INDI::PropertyLight motorLights {4};
        INDI::PropertyText motorStatus {4};
        INDI::PropertySwitch refreshDiagnostics {1};
        INDI::PropertyText flipStatus {4};
        INDI::PropertyText refraction {3};
        Clock::time_point nextDiagnostics {};
        std::optional<Clock::time_point> diagnosticDeadline;
        std::optional<bool> clockReady, referenceTrusted;
        std::optional<double> poleLimit;
        std::string airTemperature, airPressure;
        bool airValid {true};
        int mountError {-1};
        bool pausedAtHome {false};
        bool hasNewStatus {false};
        double stepsPerDegree {0};

        void initHostClock();
        void resetHostClock();
        void monitorCameras();
        bool receiveTime(const char *dev, const char *name, char *texts[], char *names[], int n);
        bool syncHostClock(bool manual);
        bool clockResult(IPState state, const std::string &message);
        INDI::PropertySwitch clockMode {3};
        INDI::PropertySwitch clockSync {1};
        INDI::PropertyNumber clockThreshold {1};
        INDI::PropertyNumber clockOffset {1};
        INDI::PropertyText clockStatus {3};
        INDI::PropertyText clockCameras {2};
        std::set<std::pair<std::string, std::string>> busyExposures;
        std::optional<std::chrono::system_clock::time_point> clientUTC;
        Clock::time_point receivedAt {};
        bool clockChecked {false};

        // F1 and F2 are polar adjusters on this tracker. They must never be
        // offered to autofocus clients as optical focusers.
        struct PolarAxis
        {
            std::string prefix;
            INDI::PropertyNumber offset {1};
            INDI::PropertySwitch action {3};
            INDI::PropertyNumber travel {2};
            double arcsecPerStep {0};
            int32_t minimum {0}, maximum {0}, position {0};
            std::optional<int32_t> target;
            bool stopping {false};
        };
        std::array<PolarAxis, 2> polar;
        INDI::PropertyNumber stepSize {1};
        INDI::PropertySwitch reverse {2};
        INDI::PropertySwitch polarStop {1};
        INDI::PropertySwitch polarCenter {2};
        void initPolarControls();
        void updatePolarControls();
        void detectAxis(PolarAxis &axis);
        bool readPosition(PolarAxis &axis, bool &inMotion);
        void showTravel(PolarAxis &axis);
        int axisSign(const PolarAxis &axis) const;
        bool jog(PolarAxis &axis, int button);
        void pollPolar();
        bool stopPolar();
        bool polarMoving() const;
        bool polarSwitch(const char *name, ISState *states, char *names[], int n);
};
