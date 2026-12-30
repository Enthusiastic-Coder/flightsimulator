#pragma once

#include "WheelSpringForceGenerator.h"
#include <vector>

namespace AircraftWheel
{
enum class StaticSupportMode { NominalTravel, AuthoredGeometry, UnilateralGeometry };

struct StaticSupport
{
    Vector3D point;
    double normal;
};

// Small-displacement heave, roll and pitch balance using the same spring
// and progressive bump stop as the contact solver. Damping is absent at rest.
inline std::vector<StaticSupport> staticSupport(
    const std::vector<WheelSpringForceGenerator*>& wheels, const Vector3D& cg, double weight,
    StaticSupportMode mode = StaticSupportMode::NominalTravel)
{
    if (wheels.size() < 3)
        return {};
    std::vector<StaticSupport> result;
    result.reserve(wheels.size());
    double stiffness = 0;
    for (auto* wheel : wheels)
    {
        auto& spring = wheel->spring();
        if (!spring.usesAircraftWheelContact())
            return {};
        stiffness += spring.aircraftSpringStiffness();
        result.push_back({spring.aircraftUnloadedPoint(wheel->getContactPoint()),0});
    }

    const bool authoredGeometry = mode != StaticSupportMode::NominalTravel;
    const bool unilateral = mode == StaticSupportMode::UnilateralGeometry;
    double referenceHeight = result.front().point.y;
    for (const auto& station : result)
        referenceHeight = std::max(referenceHeight, station.point.y);
    const auto heightOffset = [authoredGeometry, referenceHeight](const Vector3D& point) {
        return authoredGeometry ? point.y - referenceHeight : 0.0;
    };

    double pose[]{weight/stiffness,0,0};
    for (int iteration = 0; iteration < 12; ++iteration)
    {
        double jacobian[3][4]{};
        jacobian[0][3] = weight;
        bool supported = true;
        int supportingStations = 0;
        for (std::size_t i = 0; i < result.size(); ++i)
        {
            const auto& point = result[i].point;
            const auto& spring = wheels[i]->spring();
            const double arm[] = {1, point.x-cg.x, point.z-cg.z};
            const double stroke = spring.aircraftStroke();
            const double compression = pose[0] + pose[1]*arm[1] + pose[2]*arm[2] - heightOffset(point);
            const double k = spring.aircraftSpringStiffness();
            const double design = 9.80665*spring.channelMass();
            const double force = spring.aircraftStaticLoad(compression);
            const double bump = std::max(0.0,compression-0.8*stroke);
            const double slope = force > 0 && (spring.aircraftWheelParameters().compliantTravelStop || force < 6*design)
                ? k*(1+6*bump/stroke) : 0;
            supportingStations += slope > 0;
            // Authored geometry permits settled support on the bump stop.
            // A station at the force cap has no stiffness and cannot define a stable fit.
            supported &= authoredGeometry ? slope > 0 : (compression > 0 && compression < stroke);
            result[i].normal = force;
            for (int row = 0; row < 3; ++row)
            {
                jacobian[row][3] -= force*arm[row];
                for (int col = 0; col < 3; ++col)
                    jacobian[row][col] += slope*arm[row]*arm[col];
            }
        }
        if (std::abs(jacobian[0][3]) < .001 && std::abs(jacobian[1][3]) < .01 &&
            std::abs(jacobian[2][3]) < .01)
        {
            if ((!unilateral && !supported) || (unilateral && supportingStations < 3))
                return {};
            for (auto& station : result)
                // The terrain fitter needs the effective support plane, including
                // bump-stop compression. Runtime contact and animation still cap strut travel.
                station.point.y += pose[0] + pose[1]*(station.point.x-cg.x) +
                                   pose[2]*(station.point.z-cg.z) - heightOffset(station.point);
            return result;
        }
        for (int col = 0; col < 3; ++col)
        {
            int pivot = col;
            for (int row = col+1; row < 3; ++row)
                if (std::abs(jacobian[row][col]) > std::abs(jacobian[pivot][col]))
                    pivot = row;
            if (std::abs(jacobian[pivot][col]) < 1e-8)
                return {};
            for (int j = col; j < 4; ++j)
                std::swap(jacobian[col][j],jacobian[pivot][j]);
            const double scale = jacobian[col][col];
            for (int j = col; j < 4; ++j)
                jacobian[col][j] /= scale;
            for (int row = 0; row < 3; ++row)
            {
                if (row == col)
                    continue;
                const double factor = jacobian[row][col];
                for (int j = col; j < 4; ++j)
                    jacobian[row][j] -= factor*jacobian[col][j];
            }
        }
        for (int i = 0; i < 3; ++i)
            pose[i] += jacobian[i][3];
    }
    return {};
}
}
