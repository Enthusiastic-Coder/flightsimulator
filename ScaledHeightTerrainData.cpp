#include "HeightData.h"
#include "stdafx.h"
#include "ScaledHeightTerrainData.h"
#include <algorithm>
#include <cmath>
#include <limits>

void ScaledHeightTerrainData::Load(const HeightTerrainData & heightData, unsigned short tileDims)
{
	_Location = heightData.GetLocation();
	_dims.setDims(tileDims + 1);
	_heightData.resize(_dims.product());
	_boundary.set(_Location, tileDims);

	double dFactor = double((heightData.GetDimensions() - 2)) / (_dims.getX() - 1);

	double xpos(0.0), zpos(0.0);
	int zz(0), xx(0);

	for (int z = 0; z < _dims.getY(); z++)
	{
		zz = floorl(zpos = z * dFactor);

		for (int x = 0; x < _dims.getX(); x++)
		{
			xx = floorl(xpos = x * dFactor);

			Vector3D vTopLeft(xx, heightData(xx, zz), zz);
			Vector3D vTopRight(xx + 1, heightData(xx + 1, zz), zz);
			Vector3D vBottomLeft(xx, heightData(xx, zz + 1), zz + 1);

			Vector3D vA = vBottomLeft - vTopLeft;
			Vector3D vB = vTopRight - vTopLeft;
			Vector3D vN = (vA ^ vB).Unit();
			Vector3D fullPt = vA + vB;

			Vector3D offSet((xpos - xx) * fullPt.x + vTopLeft.x, 0, (zpos - zz) * fullPt.z + vTopLeft.z);

			_heightData[_dims.toArrayPos(x, z)] = PlaneF(vN.toFloat(), vTopLeft.toFloat()).Height(offSet.toFloat());
		}
	}
}

void ScaledHeightTerrainData::gradeFootprint(const std::array<GPSLocation, 4>& corners, short elevation)
{
    std::array<std::pair<double, double>, 4> footprint;
    for (std::size_t i = 0; i < corners.size(); ++i)
        footprint[i] = indexFromGPS(corners[i]);

    double minX = footprint[0].first, maxX = minX;
    double minZ = footprint[0].second, maxZ = minZ;
    for (const auto& [x, z] : footprint)
    {
        minX = std::min(minX, x);
        maxX = std::max(maxX, x);
        minZ = std::min(minZ, z);
        maxZ = std::max(maxZ, z);
    }

    const auto coversCell = [&](int x, int z)
    {
        // The grid-aligned axes are handled by the loop bounds. Check the
        // other separating axes against the convex runway footprint.
        for (std::size_t i = 0; i < footprint.size(); ++i)
        {
            const auto& [ax, az] = footprint[i];
            const auto& [bx, bz] = footprint[(i + 1) % footprint.size()];
            const double nx = bz - az;
            const double nz = ax - bx;
            const double padding = (std::abs(nx) + std::abs(nz)) / 2;
            const auto side = [&](const auto& point) {
                return nx * (point.first - x - 0.5) + nz * (point.second - z - 0.5);
            };
            const bool outside = std::all_of(footprint.begin(), footprint.end(),
                [&](const auto& point) { return side(point) > padding; })
                || std::all_of(footprint.begin(), footprint.end(),
                [&](const auto& point) { return side(point) < -padding; });
            if (outside)
                return false;
        }
        return true;
    };

    const int lastX = _dims.getX() - 1;
    const int lastZ = _dims.getY() - 1;
    for (int z = std::max(0, static_cast<int>(std::floor(minZ)));
         z <= std::min(lastZ - 1, static_cast<int>(std::floor(maxZ))); ++z)
    {
        for (int x = std::max(0, static_cast<int>(std::floor(minX)));
             x <= std::min(lastX - 1, static_cast<int>(std::floor(maxX))); ++x)
        {
            if (!coversCell(x, z))
                continue;

            // Include both triangle stencils and the surrounding mesh vertices.
            // Build() can read the preceding height cell, and a mesh vertex at
            // a grid boundary can query that side of the boundary as well.
            for (int row = std::max(0, z - 2); row <= std::min(lastZ, z + 1); ++row)
                for (int column = std::max(0, x - 2); column <= std::min(lastX, x + 1); ++column)
                    _heightData[_dims.toArrayPos(column, row)] = elevation;
        }
    }
    _bDirty = true;
}

void ScaledHeightTerrainData::Build()
{
	if (!_bDirty)
		return;

	GPSTileBoundary space;
	space.set(GetLocation(), _dims.getX() - 1);
	_planeTopLeft.resize(_dims.product());
	_planeBottomRight.resize(_dims.product());
	double dFactor = double((_dims.getX() - 2)) / (_dims.getX() - 1);
	int zz(0), xx(0);

	//GPSLocation gps[4];
	//gps[0] = GPSLocation( 36.128996,-5.363291);
	//gps[1] = GPSLocation( 36.128996, -5.334875 );
	//gps[2] = GPSLocation( 36.135094, -5.334875 );
	//gps[3] = GPSLocation( 36.129000, -5.363291 );
	//float fAvgHeight = calcAverageHeight(gps);

	////////////////////////////////////////////////////////////

	for (int z = 0; z < _dims.getY(); z++)
	{
		zz = floorl(z * dFactor);

		for (int x = 0; x < _dims.getX(); x++)
		{
			xx = floorl(x * dFactor);

			float fHeightTopLeft = HeightTerrainData::operator()(xx, zz);
			float fHeightTopRight = HeightTerrainData::operator()(xx + 1, zz);
			float fHeightBottomLeft = HeightTerrainData::operator()(xx, zz + 1);
			float fHeightBottomRight = HeightTerrainData::operator()(xx + 1, zz + 1);

			Vector3D vTopLeft(xx, fHeightTopLeft, zz);
			Vector3D vTopRight(xx + 1, fHeightTopRight, zz);
			Vector3D vBottomLeft(xx, fHeightBottomLeft, zz + 1);
			Vector3D vBottomRight(xx + 1, fHeightBottomRight, zz + 1);

			Vector3D vScaledTopLeft = space.position(vTopLeft);
			Vector3D vScaledTopRight = space.position(vTopRight);
			Vector3D vScaledBottomLeft = space.position(vBottomLeft);
			Vector3D vScaledBottomRight = space.position(vBottomRight);

			bool bEvenNode = (x + z) % 2 == 0;

			Vector3D vScaledA;
			Vector3D vScaledB;

			if (bEvenNode)
			{
				vScaledA = vScaledBottomRight - vScaledTopLeft;
				vScaledB = vScaledTopRight - vScaledTopLeft;
			}
			else
			{
				vScaledA = vScaledTopLeft - vScaledTopRight;
				vScaledB = vScaledBottomLeft - vScaledTopRight;
			}

			Vector3D vScaledN = (vScaledA ^ vScaledB).Unit();

			int idx = _dims.toArrayPos(x, z);

			_planeTopLeft[idx] = PlaneF(vScaledN.toFloat(), Vector3F(0, fHeightTopLeft, 0));

			Vector3D vScaledA2;
			Vector3D vScaledB2;

			if (bEvenNode)
			{
				vScaledA2 = vScaledBottomLeft - vScaledTopLeft;
				vScaledB2 = vScaledBottomRight - vScaledTopLeft;
			}
			else
			{
				vScaledA2 = vScaledBottomLeft - vScaledTopRight;
				vScaledB2 = vScaledBottomRight - vScaledTopRight;
			}

			Vector3D vScaledN2 = (vScaledA2 ^ vScaledB2).Unit();

			_planeBottomRight[idx] = PlaneF(vScaledN2.toFloat(),
				bEvenNode ? Vector3F(0, fHeightTopLeft, 0) : Vector3F((vScaledBottomRight - vScaledTopLeft).x, fHeightTopRight, 0));
		}
	}

	_bDirty = false;
}

std::pair<double, double> ScaledHeightTerrainData::indexFromGPS(GPSLocation pt) const
{
	return _boundary.getIndexFromGPSOffset(pt - GetLocation());
}

GPSLocation ScaledHeightTerrainData::getGPSOffsetFromIndex(int x, int z) const
{
	return _boundary.getGPSOffsetFromIndex(x, z) + GetLocation();
}

float ScaledHeightTerrainData::calcAverageHeight(GPSLocation boundary[4]) const
{
	GPSLocation gpsOffsets[4];

	for (int i = 0; i < 4; i++)
		gpsOffsets[i] = boundary[i] - GetLocation();

	float fHeight(0.0f);
	int iCount(0);

	for (int z = 0; z < _dims.getY(); z++)
	{
		for (int x = 0; x < _dims.getX(); x++)
		{
			if (_boundary.isIndexContained(gpsOffsets, x, z))
			{
				fHeight += HeightTerrainData::operator()(x, z);
				iCount++;
			}
		}
	}

	if (iCount == 0)
		return 0.0f;

	return fHeight / iCount;
}

bool ScaledHeightTerrainData::getHeightFromPosition(const GPSLocation& location, HeightData& heightData) const /*override*/
{
	PlaneF plane;
	Vector3F offset;

	if (!GetPlane(location, plane, &offset))
		return false;

	heightData.setData(location._height - plane.Height(offset), plane.GetQ());

	return true;
}

float ScaledHeightTerrainData::operator()(const GPSLocation &location) const
{
	PlaneF plane;
	Vector3F offset;

	if (!GetPlane(location, plane, &offset))
		return 0.0f;

	return plane.Height(offset);
}

bool ScaledHeightTerrainData::PointIsContained(const GPSLocation& location) const
{
	GPSLocation offset = location - GetLocation();
	return(offset._lat >= 0 && offset._lat <= 1.0 && offset._lng >= 0.0 && offset._lng <= 1.0);
}

Vector3F ScaledHeightTerrainData::GetNormal(const GPSLocation& location) const
{
	PlaneF plane;

	if (!GetPlane(location, plane))
		return Vector3F(0, 1, 0);

	return plane.N;
}

bool ScaledHeightTerrainData::GetPlane(const GPSLocation& location, PlaneF& plane, Vector3F * pPtOffset) const
{
	if (_planeTopLeft.size() == 0)
		return false;

	if (_planeBottomRight.size() == 0)
		return false;

	if (!PointIsContained(location))
		return false;

	std::pair<double, double>  dMatrixPos = _boundary.getIndexFromGPSOffset(location - GetLocation());
	std::pair<long, long> lMatrixPos = std::make_pair((long)floorl(dMatrixPos.first), (long)floorl(dMatrixPos.second));

	double dU = (dMatrixPos.first - lMatrixPos.first);
	double dV = (dMatrixPos.second - lMatrixPos.second);

	if (fabs(dV) < std::numeric_limits<float>::epsilon())
		if (dV < 0.0)
			dV = -std::numeric_limits<float>::epsilon();
		else
			dV = std::numeric_limits<float>::epsilon();

	bool bEvenNode = (lMatrixPos.first + lMatrixPos.second) % 2 == 0;
	double dGradUV = (bEvenNode ? dU : 1.0 - dU) / dV;

	int idx = _dims.toArrayPos(lMatrixPos.first, lMatrixPos.second);
	plane = (dGradUV > 1.0) ? _planeTopLeft[idx] : _planeBottomRight[idx];

	if (pPtOffset)
		*pPtOffset = (_boundary.position(dMatrixPos.first, location._height, dMatrixPos.second) -
			_boundary.position(lMatrixPos.first, 0, lMatrixPos.second)).toFloat();

	return true;
}
