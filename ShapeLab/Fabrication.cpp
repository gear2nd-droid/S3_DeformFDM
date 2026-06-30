#include <Eigen/Eigen>
#include <Eigen/PardisoSupport>

#include "Fabrication.h"
#include "GLKGeometry.h"

void Fabrication::initial(QMeshPatch* tetModel, PolygenMesh* isoLayerSet, QMeshPatch* nozzle) {

	m_tetModel = tetModel;
	m_isoLayerSet = isoLayerSet;
	m_nozzle = nozzle;

	m_tetModel->drawOverhangSurface = false;
	m_nozzle->drawThisPatch = true;
	m_tetModel->drawStressField = false;
}

void Fabrication::initial(QMeshPatch* tetModel) {

	m_tetModel = tetModel;
}













//===============================================================
#define SMALL_NUM  0.00000001 // anything that avoids division overflow
//===============================================================
// intersect3D_SegmentPlane():
//    Input:  S = a segment, and Pn = a plane = {Point V0; Vector n;}
//    Output: Intersect_P = the intersect point (when it exists)
//    Return: 0 = disjoint (no intersection)
//            1 = intersection in the unique point *I0
//            2 = the segment lies in the plane
int Fabrication::_intersect3D_SegmentPlane(
	Eigen::Vector3d Segment_P0, Eigen::Vector3d Segment_P1,
	Eigen::Vector3d Plane_V0, Eigen::Vector3d Plane_Nor,
	Eigen::Vector3d& Intersect_P
){
	Eigen::Vector3d    u = Segment_P1 - Segment_P0;
	Eigen::Vector3d    w = Segment_P0 - Plane_V0;

	double D = Plane_Nor.dot(u);
	double N = -Plane_Nor.dot(w);

	if (fabs(D) < SMALL_NUM) {          // Line segment and plane parallel
		if (N == 0)                     // segment is on the plane
			return 2;
		else
			return 0;                   // no intersection (parallel)
	}
	// they are not parallel
	// compute intersect param
	double sI = N / D;
	if (sI < 0 || sI > 1)
		return 0;                       // no intersection

	Intersect_P = Segment_P0 + sI * u;  // intersection node
	return 1;
}
//===============================================================

