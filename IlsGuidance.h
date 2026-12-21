#pragma once

#include <optional>

// Keep existing numeric values stable for persisted Heathrow settings.
enum class IlsRunway { Off, R27R, R27L, R09L, R09R, R27, R09, Count };

inline constexpr bool isGibraltarIls(IlsRunway runway)
{
    return runway == IlsRunway::R27 || runway == IlsRunway::R09;
}

struct IlsGuidance
{
    IlsRunway runway = IlsRunway::Off;
    std::optional<double> localizerDots;  // Positive moves the cue right.
    std::optional<double> glideSlopeDots; // Positive moves the cue up.
    std::optional<int> thresholdDistanceTenthsNm;
    std::optional<double> targetBankDegrees;
    std::optional<double> pitchCorrectionDegrees;

    bool operator==(const IlsGuidance& other) const noexcept
    {
        return runway == other.runway && localizerDots == other.localizerDots &&
            glideSlopeDots == other.glideSlopeDots &&
            thresholdDistanceTenthsNm == other.thresholdDistanceTenthsNm &&
            targetBankDegrees == other.targetBankDegrees &&
            pitchCorrectionDegrees == other.pitchCorrectionDegrees;
    }
};
