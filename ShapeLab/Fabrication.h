#pragma once
class PolygenMesh;
class QMeshPatch;
#include "../QMeshLib/PolygenMesh.h"

class Fabrication
{
public:
	Fabrication() {};
	~Fabrication() {};

	void initial(QMeshPatch* tetModel);

	void initial(QMeshPatch* tetModel, PolygenMesh* isoLayerSet, QMeshPatch* nozzle);


private:


	int _intersect3D_SegmentPlane(
		Eigen::Vector3d Segment_P0, Eigen::Vector3d Segment_P1,
		Eigen::Vector3d Plane_V0, Eigen::Vector3d Plane_Nor,
		Eigen::Vector3d& Intersect_P);


private:
	QMeshPatch* m_tetModel;
	PolygenMesh* m_isoLayerSet;
	QMeshPatch* m_nozzle;
};