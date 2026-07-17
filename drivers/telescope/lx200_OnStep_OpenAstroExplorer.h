/*
    LX200 OnStep OpenAstroExplorer

    Copyright (C) 2003-2026 Jasem Mutlaq (mutlaqja@ikarustech.com)
    Copyright (C) 2026 Danny Nguyen

    This library is free software; you can redistribute it and/or
    modify it under the terms of the GNU Lesser General Public
    License as published by the Free Software Foundation; either
    version 2.1 of the License, or (at your option) any later version.
*/

#pragma once

#include "lx200_OnStep.h"

#include <cstddef>
#include <cstdint>

class LX200_OnStep_OpenAstroExplorer : public LX200_OnStep
{
    public:
        LX200_OnStep_OpenAstroExplorer();

        const char *getDefaultName() override;
        bool initProperties() override;
        bool updateProperties() override;
        bool ISNewNumber(const char *dev, const char *name, double values[], char *names[], int n) override;
        bool ISNewSwitch(const char *dev, const char *name, ISState *states, char *names[], int n) override;

    protected:
        bool SetTrackEnabled(bool enabled) override;
        bool saveConfigItems(FILE *fp) override;

    private:
        void resetPolarAdjustmentState();
        void setSimulatedPolarScales();
        void queryPolarAdjustmentAxes();
        bool queryPolarAxis(int axisNumber, const char *axisLabel, double &scale);
        bool queryPolarAxisAvailability(int axisNumber, const char *axisLabel);
        bool queryPolarAxisScale(int axisNumber, const char *axisLabel, double &scale);
        bool parsePositiveFiniteDouble(const char *response, double &value) const;
        bool processPolarAdjustmentNumber(INDI::PropertyNumber &property, const char *axisLabel,
                                          double values[], char *names[], int n);
        bool processPolarJog(INDI::PropertySwitch &commandProperty, const char *axisLabel, int axisNumber,
                             INDI::PropertyNumber &offsetProperty, bool axisAvailable,
                             double arcsecondsPerRawStep);
        bool formatPolarJogCommand(int axisNumber, int64_t rawSteps, char *cmd, size_t cmdLength) const;

        INDI::PropertyNumber OAEAltitudeJogNP {1};
        INDI::PropertySwitch OAEAltitudeJogSP {1};
        INDI::PropertyNumber OAEAzimuthJogNP {1};
        INDI::PropertySwitch OAEAzimuthJogSP {1};

        bool OAEAltitudeAxisAvailable {false};
        bool OAEAzimuthAxisAvailable {false};
        double OAEAltitudeArcsecondsPerRawStep {0.0};
        double OAEAzimuthArcsecondsPerRawStep {0.0};
};
