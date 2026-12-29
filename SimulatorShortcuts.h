#pragma once

#include <Qt>

namespace SimulatorShortcuts
{
inline constexpr Qt::Key diagnostics = Qt::Key_F11;
inline constexpr Qt::Key windTunnel = Qt::Key_W;
inline constexpr auto windTunnelModifiers = Qt::ControlModifier | Qt::ShiftModifier;
inline constexpr Qt::Key csvRecord = Qt::Key_R;
inline constexpr Qt::KeyboardModifier csvModifier = Qt::ControlModifier;
inline constexpr Qt::Key landingLights = Qt::Key_F12;
inline constexpr Qt::Key landingGear = Qt::Key_G;
inline constexpr Qt::Key livery = Qt::Key_F10;
inline constexpr Qt::Key ils = Qt::Key_F9;
inline constexpr Qt::Key resetApproach = Qt::Key_F7;
inline constexpr Qt::Key a320TrimDown = Qt::Key_3;
inline constexpr Qt::Key a320TrimUp = Qt::Key_4;
inline constexpr Qt::Key a320TrimNeutral = Qt::Key_0;
}
