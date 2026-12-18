#pragma once

#include <map>
#include <string>
#include <jibbs/math/MassChannel.h>

class MeshModel;

class RigidBodyMeshManager
{
public:
	~RigidBodyMeshManager();

	static RigidBodyMeshManager& get();

	void addModel(std::string filename, MeshModel*, MassChannel&);
    void unLoadAll();

protected:
	void referenceModel(std::string id, MeshModel* m, MassChannel&);

private:
	RigidBodyMeshManager();

	std::map<std::string,MeshModel*> _meshModelMap;
};

