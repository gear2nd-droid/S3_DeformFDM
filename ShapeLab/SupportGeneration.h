#pragma once

class PolygenMesh;
class QMeshPatch;
#include "../QMeshLib/PolygenMesh.h"

typedef struct qHullSet {
	int faceNum;	double* normalVec;	double* offset;
	int vertNum;	double* vertPos;
	unsigned int* faceTable;	//	Note that: the index starts from '1'
}QHULLSET;

class SupportGeneration {

public:
	SupportGeneration() {};
	~SupportGeneration() {};

	void initial(QMeshPatch* tetPatch, QMeshPatch* platform, PolygenMesh* supportModelSet);

	void initial(QMeshPatch* tetPatch, QMeshPatch* tetSurface, QMeshPatch* tetSupport);

	

private:
	void _moveModel_up_4_initialGuess_generation(double upHeight);
	void _movePlatform_2_modelCenter();

	void _index_initial(QMeshPatch* patch, bool is_TetMesh);
	bool IntersectTriangle(const Eigen::Vector3d& orig, const Eigen::Vector3d& dir,
		Eigen::Vector3d& v0, Eigen::Vector3d& v1, Eigen::Vector3d& v2);
	
	void _compTetMeshVolumeMatrix(QMeshPatch* tetSupport);

	int _remove_allFile_in_Dir(std::string dirPath);


public:

private:
	QMeshPatch* m_tetPatch = NULL;
	QMeshPatch*	m_platform = NULL;
	PolygenMesh* m_supportModelSet = NULL;

	QMeshPatch* m_tetSurface = NULL;
	QMeshPatch* m_tetSupport = NULL;

	PolygenMesh* m_layerSet = NULL;
	
	double tau = 45.0;					//Tet surface normal detection angle
	double m_tetMoveUp_Height = 0.0;	//platform Height
	double detectRadius_ratio = 1.5;	//detection radius ratio
	double bottomHeight_threshold = 1.0;
	double C = 1.0;
	int m_compatibleLayer_Num = -1;
	double m_bottom_Threshold = 1.0;	//the height threshold of bottom

	bool hostNode_decent_alongNormal = false; //true -> vertical
};
