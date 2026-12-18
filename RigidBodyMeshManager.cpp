#include "stdafx.h"
#include "RigidBodyMeshManager.h"
#include "MeshModel.h"
#include <QtLogging>

RigidBodyMeshManager::RigidBodyMeshManager()
{
}


RigidBodyMeshManager::~RigidBodyMeshManager()
{
    unLoadAll();
}

RigidBodyMeshManager& RigidBodyMeshManager::get()
{
	static RigidBodyMeshManager m;
	return m;
}

void RigidBodyMeshManager::addModel(std::string sMeshName, MeshModel* model, MassChannel &mc)
{
	MeshModel *oldmodel = _meshModelMap[sMeshName];
	if (oldmodel != nullptr)
		delete oldmodel;

	referenceModel(sMeshName, model, mc);
}

void RigidBodyMeshManager::unLoadAll()
{
    for (auto& it : _meshModelMap)
        delete it.second;

    _meshModelMap.clear();
}

void RigidBodyMeshManager::referenceModel(std::string sMeshName, MeshModel * model, MassChannel &mc)
{
	mc.setCGOffset(model->getCentroidPt());
	model->calcMomentOfInertia(mc);
	model->BuildVertexBuffers();
	mc.setMOIFactor(3.0f);
	Matrix3x3F moi = mc.MOI();

	qInfo("Mesh :%s", sMeshName.c_str());
	qInfo("MOI :\n [%.2f, %.2f, %.2f\n "
		"[%.2f, %.2f, %.2f]\n "
		"[%.2f, %.2f, %.2f]]",
		moi.e11, moi.e12, moi.e13,
		moi.e21, moi.e22, moi.e23,
		moi.e31, moi.e32, moi.e33
	);

	_meshModelMap[sMeshName] = model;
}
