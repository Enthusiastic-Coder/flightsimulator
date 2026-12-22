// Standalone numerical checks for AerodynamicPanelMath.h.
// Include the repository root and sdk/include when compiling this file.
#include "AerodynamicPanelMath.h"
#include <cassert>
#include <initializer_list>

namespace
{
bool near(const Vector3F& a, const Vector3F& b)
{
    return (a - b).Magnitude() < 1e-6f;
}

Vector3F mirrorX(const Vector3F& v)
{
    return {-v.x, v.y, v.z};
}

void checkMirroredPair(const Vector3F (&left)[4], const Vector3F (&right)[4])
{
    const auto leftNormal = AerodynamicPanelMath::quadNormal(left);
    const auto rightNormal = AerodynamicPanelMath::quadNormal(right);
    assert(near(rightNormal, mirrorX(leftNormal)));
    assert(leftNormal.y > 0 && rightNormal.y > 0);

    // Use the same chord projection and pitch-moment axis as the leaf solver.
    const auto pitchAxis = [](const Vector3F (&panel)[4], const Vector3F& normal) {
        const auto rawChord = (panel[2] + panel[3]) - (panel[0] + panel[1]);
        const auto chord = (rawChord - normal * (rawChord * normal)).Unit();
        const auto span = (chord ^ normal).Unit();
        assert(std::abs(chord * normal) < 1e-6f);
        assert(std::abs(span * normal) < 1e-6f);
        assert(std::abs(span * chord) < 1e-6f);
        assert(chord.z < 0 && span.x > 0);
        return span;
    };
    assert(near(pitchAxis(right, rightNormal), -mirrorX(pitchAxis(left, leftNormal))));
}

void checkGeometry()
{
    using AerodynamicPanelMath::quadNormal;
    const Vector3F planar[4]{{0, 0, 0}, {1, 0, 0}, {1, 0, -1}, {0, 0, -1}};
    assert(near(quadNormal(planar), {0, 1, 0}));
    const Vector3F warped[4]{{0, 0, 0}, {2, 0, 0}, {1.5f, 0.3f, -2}, {0, 0.7f, -1}};
    for (int first = 0; first < 4; ++first)
    {
        const Vector3F cyclic[4]{warped[first], warped[(first + 1) % 4],
                                warped[(first + 2) % 4], warped[(first + 3) % 4]};
        assert(near(quadNormal(cyclic), quadNormal(warped)));
        const Vector3F reversed[4]{cyclic[0], cyclic[3], cyclic[2], cyclic[1]};
        assert(near(quadNormal(reversed), -quadNormal(warped)));
    }
    const Vector3F collinear[4]{{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}};
    const Vector3F nearlyCollinear[4]{{0, 0, 0}, {1, 0, 0}, {1, 0, -1e-16f}, {0, 0, -1e-16f}};
    assert(near(quadNormal(collinear), {}));
    assert(near(quadNormal(nearlyCollinear), {}));

    // Outer wing and horizontal tail quads from BAAirbusA320.body.
    const Vector3F leftWing[4]{{-17.1f, 3.96f, 5.3f}, {-6.33f, 3.15f, 1.77f},
                              {-6.40f, 3.34f, -1.93f}, {-17.16f, 4.06f, 3.79f}};
    const Vector3F rightWing[4]{{6.33f, 3.15f, 1.77f}, {17.1f, 3.96f, 5.3f},
                               {17.16f, 4.06f, 3.79f}, {6.40f, 3.34f, -1.93f}};
    checkMirroredPair(leftWing, rightWing);
    const Vector3F leftTail[4]{{-6.42f, 5.24f, 20.02f}, {-0.74f, 4.64f, 18.79f},
                              {-1.3f, 4.72f, 14.93f}, {-6.41f, 5.22f, 18.85f}};
    const Vector3F rightTail[4]{{0.74f, 4.64f, 18.79f}, {6.42f, 5.24f, 20.02f},
                               {6.41f, 5.22f, 18.85f}, {1.3f, 4.72f, 14.93f}};
    checkMirroredPair(leftTail, rightTail);
}

void checkDrag()
{
    using AerodynamicPanelMath::incrementalControlDrag;
    constexpr double q = 1000;
    constexpr double controlArea = 2;
    constexpr double profileDrag = 70;
    constexpr double inducedDrag = 40;
    assert(incrementalControlDrag(q, controlArea, 0) == 0);
    assert(incrementalControlDrag(0, controlArea, 30) == 0);
    assert(profileDrag + inducedDrag + incrementalControlDrag(q, controlArea, 0) == 110);
    const double deflections[] = {5, 10, 20, 30};
    const double expected[] = {3.0384493976, 12.0614758428, 46.7911113762, 100};
    double previous = 0;
    for (int i = 0; i < 4; ++i)
    {
        const double force = incrementalControlDrag(q, controlArea, deflections[i]);
        assert(force > previous && std::abs(force - expected[i]) < 1e-8);
        assert(force == incrementalControlDrag(q, controlArea, -deflections[i]));
        previous = force;
    }
    // Express the same hinge deflection in parent frames with different pitch.
    // The absolute parent pitch is not an input to the production formula.
    for (double parentPitch : {-30.0, 0.0, 25.0})
    {
        assert(incrementalControlDrag(q, controlArea, parentPitch - parentPitch) == 0);
        assert(std::abs(incrementalControlDrag(q, controlArea, (parentPitch + 10) - parentPitch)
                        - expected[1]) < 1e-8);
    }
}
}

int main()
{
    checkGeometry();
    checkDrag();
}
