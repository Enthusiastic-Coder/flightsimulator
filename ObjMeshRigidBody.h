#pragma once

#include "AircraftObjMesh.h"
#include "JSONRigidBody.h"

class ObjMeshRigidBody : public JSONRigidBody
{
protected:
    // Values from the legacy binary mesh and the original MassChannel calculation,
    // including its 3x inertia factor. The bounds are in the authored model frame.
    struct LegacyGeometry
    {
        Vector3F centreOfGravity;
        Matrix3x3F inertia;
        BoundingBox bounds;
    };

    ObjMeshRigidBody(std::string name, QString objFile, LegacyGeometry geometry,
                     Type type = Type::NORMAL);
    void loadVisualMesh();

public:
    void initialiseGeometry() override;
    void releaseGraphics() override;
    Matrix3x3F physicalInertia() const override;
    std::optional<BoundingBox> renderBounds() const override;
    void renderMesh(Renderer* renderer, unsigned int shadowMaps) override;

private:
    QString _objFile;
    LegacyGeometry _geometry;
    AircraftObj::Textures _textures;
    std::unique_ptr<AircraftObj::Model> _model;
    std::vector<GSForceGenerator::PivotObject*> _partPivots;
};
