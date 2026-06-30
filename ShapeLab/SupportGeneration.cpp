#include <string>
#include <fstream>
#include <iostream>
#include <Eigen/Eigen>
#include <Eigen/PardisoSupport>

#include "SupportGeneration.h"
#include "../GLKLib/GLKGeometry.h"
#include "QHullLib/qhull_a.h"
#include "PMBody.h"
#include "io.h"
#include "dirent.h"
#include "alphanum.hpp"

void SupportGeneration::initial(QMeshPatch* tetPatch, QMeshPatch* platform, PolygenMesh* supportModelSet) {

	m_tetPatch = tetPatch;
	m_platform = platform;
	m_supportModelSet = supportModelSet;
	tau = 45.0;	// support angle 25.0 (bunny and topo) 15.0 (yoga)
	m_tetMoveUp_Height = 0.0; // used for special case like bridgeSmall

	this->_moveModel_up_4_initialGuess_generation(m_tetMoveUp_Height);
	this->_movePlatform_2_modelCenter();

	m_tetPatch->drawOverhangSurface = true;
	m_platform->drawThisPatch = true;
	m_tetPatch->drawStressField = false;
}

// for compatible Layer generation
void SupportGeneration::initial(QMeshPatch* tetPatch, QMeshPatch* tetSurface, QMeshPatch* tetSupport) {

	m_tetPatch = tetPatch;
	m_tetSurface = tetSurface;
	m_tetSupport = tetSupport;

	this->_index_initial(m_tetSupport, true);

	m_tetPatch->drawOverhangSurface = false;
	m_tetPatch->drawStressField = false;
}

void SupportGeneration::_moveModel_up_4_initialGuess_generation(double upHeight) {

	double xx, yy, zz;
	for (GLKPOSITION Pos = m_tetPatch->GetNodeList().GetHeadPosition(); Pos;) {
		QMeshNode* Node = (QMeshNode*)m_tetPatch->GetNodeList().GetNext(Pos);

		Node->GetCoord3D(xx, yy, zz);
		Node->SetCoord3D(xx, (yy + m_tetMoveUp_Height), zz);
	}
}

void SupportGeneration::_movePlatform_2_modelCenter() {

	double centerXx, centerYy, centerZz;
	double minYy = 9999.99;
	for (GLKPOSITION Pos = m_tetPatch->GetNodeList().GetHeadPosition(); Pos;) {
		QMeshNode* node = (QMeshNode*)m_tetPatch->GetNodeList().GetNext(Pos);

		double xx, yy, zz;
		node->GetCoord3D(xx, yy, zz);
		if (minYy > yy) minYy = yy;
		centerXx += xx; centerYy += yy; centerZz += zz;
	}

	centerXx /= m_tetPatch->GetNodeNumber();
	centerZz /= m_tetPatch->GetNodeNumber();

	for (GLKPOSITION Pos = m_platform->GetNodeList().GetHeadPosition(); Pos;) {
		QMeshNode* node = (QMeshNode*)m_platform->GetNodeList().GetNext(Pos);

		double xx, yy, zz;
		node->GetCoord3D(xx, yy, zz);

		xx += centerXx;
		zz += centerZz;

		node->SetCoord3D(xx, yy, zz);
	}
}



















/* Function for detecting the boundary in the supportTET */

void SupportGeneration::_index_initial(QMeshPatch* patch, bool is_TetMesh) {

	//----initial the edge, node and face index, start from 0
	int index = 0;
	for (GLKPOSITION Pos = patch->GetEdgeList().GetHeadPosition(); Pos;) {
		QMeshEdge* Edge = (QMeshEdge*)patch->GetEdgeList().GetNext(Pos);
		Edge->SetIndexNo(index);
		index++;
	}
	index = 0;
	for (GLKPOSITION Pos = patch->GetFaceList().GetHeadPosition(); Pos;) {
		QMeshFace* Face = (QMeshFace*)patch->GetFaceList().GetNext(Pos);
		Face->SetIndexNo(index);
		Face->CalPlaneEquation(); // pre-compute the normal of face
		index++;
	}
	index = 0;
	for (GLKPOSITION Pos = patch->GetNodeList().GetHeadPosition(); Pos;) {
		QMeshNode* Node = (QMeshNode*)patch->GetNodeList().GetNext(Pos);

		Node->SetIndexNo(index);
		index++;
	}
	// only tet mesh needs reorder the index of Tetra
	if (is_TetMesh) {
		index = 0;
		for (GLKPOSITION Pos = patch->GetTetraList().GetHeadPosition(); Pos;) {
			QMeshTetra* Tetra = (QMeshTetra*)patch->GetTetraList().GetNext(Pos);

			Tetra->SetIndexNo(index);
			index++;
		}
	}
	std::cout << "Finish initializing mesh index." << std::endl;
}


/* Determine whether a ray intersect with a triangle
/ Parameters
/ orig: origin of the ray
/ dir: direction of the ray
/ v0, v1, v2: vertices of triangle
/ t(out): weight of the intersection for the ray
/ u(out), v(out): barycentric coordinate of intersection */

bool SupportGeneration::IntersectTriangle(const Eigen::Vector3d& orig, const Eigen::Vector3d& dir,
	Eigen::Vector3d& v0, Eigen::Vector3d& v1, Eigen::Vector3d& v2)
{
	// E1
	Eigen::Vector3d E1 = v1 - v0;

	// E2
	Eigen::Vector3d E2 = v2 - v0;

	// P
	Eigen::Vector3d P = dir.cross(E2);

	// determinant
	float det = E1.dot(P);

	// keep det > 0, modify T accordingly
	Eigen::Vector3d T;
	if (det > 0)
	{
		T = orig - v0;
	}
	else
	{
		T = v0 - orig;
		det = -det;
	}

	// If determinant is near zero, ray lies in plane of triangle
	if (det < 0.0001f)
		return false;

	// Calculate u and make sure u <= 1
	double t, u, v;
	u = T.dot(P);
	if (u < 0.0f || u > det)
		return false;

	// Q
	Eigen::Vector3d Q = T.cross(E1);

	// Calculate v and make sure u + v <= 1
	v = dir.dot(Q);
	if (v < 0.0f || u + v > det)
		return false;

	// Calculate t, scale parameters, ray intersects triangle
	t = E2.dot(Q);
	if (t < 0) return false;

	float fInvDet = 1.0f / det;
	t *= fInvDet;
	u *= fInvDet;
	v *= fInvDet;

	return true;
}







void SupportGeneration::_compTetMeshVolumeMatrix(QMeshPatch* tetSupport) {

	//-- This function calculate the volume matrix 
	//   for each tetrahedral elements and installed in formate
	/* [   b1 c1 d1
		   b2 c2 d2
		   b3 c3 d3
		   b4 c4 d4   ] */

	for (GLKPOSITION Pos = tetSupport->GetTetraList().GetHeadPosition(); Pos;) {
		QMeshTetra* Tet = (QMeshTetra*)tetSupport->GetTetraList().GetNext(Pos);

		Eigen::MatrixXd VolumeMatrix(4, 3);

		Eigen::Vector3d aa, bb, cc, dd, pp;
		Tet->CalCenterPos(pp(0), pp(1), pp(2));

		Tet->GetNodeRecordPtr(1)->GetCoord3D(aa(0), aa(1), aa(2));
		Tet->GetNodeRecordPtr(2)->GetCoord3D(bb(0), bb(1), bb(2));
		Tet->GetNodeRecordPtr(3)->GetCoord3D(cc(0), cc(1), cc(2));
		Tet->GetNodeRecordPtr(4)->GetCoord3D(dd(0), dd(1), dd(2));

		Eigen::Vector3d vap = pp - aa;
		Eigen::Vector3d vbp = pp - bb;

		Eigen::Vector3d vab = bb - aa;
		Eigen::Vector3d vac = cc - aa;
		Eigen::Vector3d vad = dd - aa;

		Eigen::Vector3d vbc = cc - bb;
		Eigen::Vector3d vbd = dd - bb;

		Eigen::Vector3d bd_bc = vbd.cross(vbc);
		Eigen::Vector3d ac_ad = vac.cross(vad);
		Eigen::Vector3d ad_ab = vad.cross(vab);
		Eigen::Vector3d ab_ac = vab.cross(vac);
		double volumeTet = Tet->CalVolume() * 6;

		VolumeMatrix.row(0) = bd_bc / volumeTet;
		VolumeMatrix.row(1) = ac_ad / volumeTet;
		VolumeMatrix.row(2) = ad_ab / volumeTet;
		VolumeMatrix.row(3) = ab_ac / volumeTet;

		Tet->VolumeMatrix = VolumeMatrix;
	}
}





int SupportGeneration::_remove_allFile_in_Dir(std::string dirPath) {

	struct _finddata_t fb;   //find the storage structure of the same properties file.
	std::string path;
	intptr_t    handle;
	int  resultone;
	int   noFile;            // the tag for the system's hidden files

	noFile = 0;
	handle = 0;

	path = dirPath + "/*";

	handle = _findfirst(path.c_str(), &fb);

	//find the first matching file
	if (handle != -1)
	{
		//find next matching file
		while (0 == _findnext(handle, &fb))
		{
			// "." and ".." are not processed
			noFile = strcmp(fb.name, "..");

			if (0 != noFile)
			{
				path.clear();
				path = dirPath + "/" + fb.name;

				//fb.attrib == 16 means folder
				if (fb.attrib == 16)
				{
					_remove_allFile_in_Dir(path);
				}
				else
				{
					//not folder, delete it. if empty folder, using _rmdir instead.
					remove(path.c_str());
				}
			}
		}
		// close the folder and delete it only if it is closed. For standard c, using closedir instead(findclose -> closedir).
		// when Handle is created, it should be closed at last.
		_findclose(handle);
		return 0;
	}
}















