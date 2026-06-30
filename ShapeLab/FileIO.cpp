#pragma once
#include <fstream>

#include "io.h"
#include "FileIO.h"
#include "../GLKLib/GLKGeometry.h"


//output the curved layers with splited ones OR not
void FileIO::outputIsoSurface(PolygenMesh* isoSurface, bool isSplit) {

	std::string unremeshed_isoLayer_dir = "../DataSet/remesh_operation/layers_unremeshed/";
	this->_remove_allFile_in_Dir(unremeshed_isoLayer_dir);

	int layer_index = 0; std::string LAYER_dir;

	for (GLKPOSITION posMesh = isoSurface->GetMeshList().GetHeadPosition(); posMesh != nullptr;) {
		QMeshPatch* each_layer = (QMeshPatch*)isoSurface->GetMeshList().GetNext(posMesh);

		std::vector<QMeshPatch*>  each_layer_splited;
		bool is_multiRegion = this->_splitSingleSurfacePatch_detect(each_layer);
		if (is_multiRegion && isSplit) {
			this->_splitSingleSurfacePatch_splitmesh(each_layer, each_layer_splited);
			for (int i = 0; i < each_layer_splited.size(); i++) {

				LAYER_dir = unremeshed_isoLayer_dir + std::to_string(layer_index)
					+ "_C" + std::to_string(each_layer->compatible_layer_Index);

				if (each_layer->is_SupportLayer) LAYER_dir += "_S";
				else  LAYER_dir += "_M";
				this->_output_OneSurfaceMesh(each_layer_splited[i], (LAYER_dir + "_" + std::to_string(i)));
				layer_index++;
			}
		}
		else { 
			LAYER_dir = unremeshed_isoLayer_dir + std::to_string(layer_index)
				+ "_C" + std::to_string(each_layer->compatible_layer_Index);

			if (each_layer->is_SupportLayer) LAYER_dir += "_S";
			else  LAYER_dir += "_M";

			this->_output_OneSurfaceMesh(each_layer, (LAYER_dir + "_0"));
			layer_index++;
		}
	}
	std::cout << "Finish output layers into : " << ".. / DataSet / remesh_operation / layers_unremeshed /" << std::endl;
}

bool FileIO::_splitSingleSurfacePatch_detect(QMeshPatch* each_layer) {
	//Function for detecting if single path have more than one closed region - by flooding method//

	/*---------------------------
	Detect if given a closed mesh
	---------------------------*/

	bool closedSurface = true;
	for (GLKPOSITION Pos = each_layer->GetEdgeList().GetHeadPosition(); Pos;) {
		QMeshEdge* edge = (QMeshEdge*)each_layer->GetEdgeList().GetNext(Pos);
		if (edge->GetLeftFace() == NULL || edge->GetRightFace() == NULL) { closedSurface = false; break; }
	}
	if (closedSurface) return false;

	/*-------------------------------
	give node split index by flooding
	-------------------------------*/
	bool allNodeChecked = true;
	int splitTime = 0;

	for (GLKPOSITION Pos = each_layer->GetNodeList().GetHeadPosition(); Pos;) {
		QMeshNode* thisNode = (QMeshNode*)each_layer->GetNodeList().GetNext(Pos);
		thisNode->splitIndex = -1;
	}

	do {
		splitTime++;

		//-- Find start node
		for (GLKPOSITION Pos = each_layer->GetNodeList().GetHeadPosition(); Pos;) {
			QMeshNode* thisNode = (QMeshNode*)each_layer->GetNodeList().GetNext(Pos);
			if (thisNode->splitIndex < 0) { thisNode->splitIndex = splitTime; break; }
		}

		//-- Run flooding searching
		this->_splitSingleSurfacePatch_flooding(each_layer, splitTime);

		//-- Detect if all the node has been checked
		for (GLKPOSITION Pos = each_layer->GetNodeList().GetHeadPosition(); Pos;) {
			QMeshNode* thisNode = (QMeshNode*)each_layer->GetNodeList().GetNext(Pos);
			allNodeChecked = true;
			if (thisNode->splitIndex < 0) { allNodeChecked = false; break; }
		}

	} while (!allNodeChecked);

	if (splitTime == 1) { std::cout << "This isoSurface contains single region" << std::endl; return false; }
	else {

		/*----------------------------------------------------------------------------------
		if contains more than one region, save them back to the isoSurfaceSet_splited vector
		----------------------------------------------------------------------------------*/
		each_layer->splitIndex = splitTime;
		std::cout << "This isoSurface contains " << splitTime << " regions." << std::endl;
		return true;
	}
}

void FileIO::_splitSingleSurfacePatch_flooding(QMeshPatch* isoSurface, int index) {
	int StopFlag = 0; 			QMeshNode* NeighboorNode;

	for (GLKPOSITION Pos = isoSurface->GetNodeList().GetHeadPosition(); Pos;) {
		QMeshNode* thisNode = (QMeshNode*)isoSurface->GetNodeList().GetNext(Pos);

		if (thisNode->splitIndex == index) {
			for (int i = 0; i < thisNode->GetEdgeNumber(); i++) {

				QMeshEdge* thisEdge = thisNode->GetEdgeRecordPtr(i + 1);
				if (thisNode == thisEdge->GetStartPoint()) NeighboorNode = thisEdge->GetEndPoint();
				else NeighboorNode = thisEdge->GetStartPoint();

				if (NeighboorNode->splitIndex == index) continue;
				else {
					NeighboorNode->splitIndex = index;
					StopFlag++;
				}
			}
		}
	}

	if (StopFlag > 0) _splitSingleSurfacePatch_flooding(isoSurface, index);
}

void FileIO::_splitSingleSurfacePatch_splitmesh(
	QMeshPatch* isoSurface, std::vector<QMeshPatch*>& isoSurfaceSet_splited) {
	for (int iter = 1; iter < isoSurface->splitIndex + 1; iter++) {

		QMeshPatch* patch = new QMeshPatch;
		patch->splitIndex = iter; patch->SetIndexNo(isoSurface->GetIndexNo());

		//build nodeNum and nodeTable
		float* nodeTable; int nodeNum = 0; 	double pp[3];

		for (GLKPOSITION Pos = isoSurface->GetNodeList().GetHeadPosition(); Pos;) {
			QMeshNode* thisNode = (QMeshNode*)isoSurface->GetNodeList().GetNext(Pos);
			if (thisNode->splitIndex == iter) nodeNum++;
		}
		nodeTable = (float*)malloc(sizeof(float) * nodeNum * 3);

		int index = 0;
		for (GLKPOSITION Pos = isoSurface->GetNodeList().GetHeadPosition(); Pos;) {
			QMeshNode* thisNode = (QMeshNode*)isoSurface->GetNodeList().GetNext(Pos);
			if (thisNode->splitIndex == iter) {
				thisNode->GetCoord3D(pp[0], pp[1], pp[2]);
				for (int i = 0; i < 3; i++) nodeTable[index * 3 + i] = (float)pp[i];
				thisNode->splitPatchIndex = index; //VolumetoSurfaceIndex start from 0
				index++;
			}
		}

		//build faceNum and faceTable
		unsigned int* faceTable; int faceNum = 0;
		for (GLKPOSITION Pos = isoSurface->GetFaceList().GetHeadPosition(); Pos;) {
			QMeshFace* face = (QMeshFace*)isoSurface->GetFaceList().GetNext(Pos);
			for (int i = 0; i < 3; i++) {
				if (face->GetNodeRecordPtr(i)->splitIndex == iter) {
					face->splitIndex = iter; faceNum++; break;
				}
			}
		}
		faceTable = (unsigned int*)malloc(sizeof(unsigned int) * faceNum * 3);
		index = 0;
		for (GLKPOSITION Pos = isoSurface->GetFaceList().GetHeadPosition(); Pos;) {
			QMeshFace* face = (QMeshFace*)isoSurface->GetFaceList().GetNext(Pos);
			if (face->splitIndex == iter) {
				for (int i = 0; i < 3; i++)
					faceTable[index * 3 + i] = face->GetNodeRecordPtr(i)->splitPatchIndex;
				index++;
			}
		}

		patch->constructionFromVerFaceTable(nodeNum, nodeTable, faceNum, faceTable);
		isoSurfaceSet_splited.push_back(patch);
	}
}

int FileIO::_remove_allFile_in_Dir(std::string dirPath) {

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

void FileIO::_output_OneSurfaceMesh(QMeshPatch* eachLayer, std::string path) {

	double pp[3];
	path += ".obj";
	std::ofstream nodeSelection(path);

	int index = 0;
	for (GLKPOSITION posNode = eachLayer->GetNodeList().GetHeadPosition(); posNode != nullptr;) {
		QMeshNode* node = (QMeshNode*)eachLayer->GetNodeList().GetNext(posNode);
		node->GetCoord3D(pp[0], pp[1], pp[2]);
		nodeSelection << "v " << pp[0] << " " << pp[1] << " " << pp[2] << std::endl;
		index++; node->SetIndexNo(index);
		
	}
	for (GLKPOSITION posFace = eachLayer->GetFaceList().GetHeadPosition(); posFace != nullptr;) {
		QMeshFace* face = (QMeshFace*)eachLayer->GetFaceList().GetNext(posFace);
		nodeSelection << "f " << face->GetNodeRecordPtr(0)->GetIndexNo()
			<< " " << face->GetNodeRecordPtr(1)->GetIndexNo()
			<< " " << face->GetNodeRecordPtr(2)->GetIndexNo() << std::endl;
	}
	nodeSelection.close();
}


void FileIO::output_toolpath(PolygenMesh* toolPath) {

	std::string TOOLPATH_waypoint_dir = "../DataSet/TOOL_PATH/";
	this->_remove_allFile_in_Dir(TOOLPATH_waypoint_dir);
	std::string CURVED_layer_dir = "../DataSet/CURVED_LAYER/";
	this->_remove_allFile_in_Dir(CURVED_layer_dir);

	std::vector<QMeshPatch*> toolpath_list;

	std::vector<QMeshPatch*> layer_list;

	int min_CompatibleLayer_ind = 1000000; int max_CompatibleLayer_ind = -1000000;
	for (GLKPOSITION Pos = toolPath->GetMeshList().GetHeadPosition(); Pos;) {
		QMeshPatch* each_toolpath = (QMeshPatch*)toolPath->GetMeshList().GetNext(Pos);

		if (each_toolpath->compatible_layer_Index > max_CompatibleLayer_ind)
			max_CompatibleLayer_ind = each_toolpath->compatible_layer_Index;

		if (each_toolpath->compatible_layer_Index < min_CompatibleLayer_ind)
			min_CompatibleLayer_ind = each_toolpath->compatible_layer_Index;
	}

	for (int i = min_CompatibleLayer_ind; i <= max_CompatibleLayer_ind; i++) {

		bool find_Support;
		if (toolpath_list.size() == 0) find_Support = true;
		else find_Support = toolpath_list.back()->is_SupportLayer;

		// get split num of layer/toolpath i
		int splitNum = _getSplitNumber_with_CompatibleLayer_ind(i, toolPath, find_Support);

		for (int j = 0; j < splitNum; j++) {
			QMeshPatch* founded_toolpath = _getToolpath_with_CompatibleLayer_ind(i, toolPath, find_Support);

			if (founded_toolpath != NULL) {
				toolpath_list.push_back(founded_toolpath);
				layer_list.push_back(founded_toolpath->attached_Layer);
			}
		}

		// inverse find type
		find_Support = !find_Support;

		// get split num of layer/toolpath i
		splitNum = _getSplitNumber_with_CompatibleLayer_ind(i, toolPath, find_Support);

		for (int j = 0; j < splitNum; j++) {
			QMeshPatch* founded_toolpath = _getToolpath_with_CompatibleLayer_ind(i, toolPath, find_Support);

			if (founded_toolpath != NULL) {
				toolpath_list.push_back(founded_toolpath);
				layer_list.push_back(founded_toolpath->attached_Layer);
			}
		}
	}

	//protection code
	int toolpath_Num = toolPath->GetMeshList().GetCount();
	std::cout << "toolpath_Num: " << toolpath_Num << std::endl;
	if (toolpath_list.size() != toolpath_Num) {
		std::cout << "toolpath_list.size(): " << toolpath_list.size() << std::endl;
		std::cout << "Error: toolpath number is not same with toolpath list. please check" << std::endl;
		return;
	}

	//output waypoints
	for (int i = 0; i < toolpath_list.size(); i++) {

		QMeshPatch* each_toolpath = toolpath_list[i];

		std::string eachToolpath_dir;
		if (each_toolpath->is_SupportLayer) {
			eachToolpath_dir = TOOLPATH_waypoint_dir + std::to_string(i) + "S.txt";
		}
		else {
			eachToolpath_dir = TOOLPATH_waypoint_dir + std::to_string(i) + ".txt";
		}


		std::ofstream toolpathFile(eachToolpath_dir);

		double pp[3]; double n[3];
		QMeshEdge* sEdge = (QMeshEdge*)each_toolpath->GetEdgeList().GetHead(); // the first Edge of Toolpath
		QMeshNode* sNode = sEdge->GetStartPoint();
		sNode->GetCoord3D(pp[0], pp[1], pp[2]); sNode->GetNormal(n[0], n[1], n[2]);
		toolpathFile << pp[0] << " " << pp[1] << " " << pp[2] << " " << n[0] << " " << n[1] << " " << n[2] << std::endl;

		for (GLKPOSITION posEdge = each_toolpath->GetEdgeList().GetHeadPosition(); posEdge != nullptr;) {
			QMeshEdge* Edge = (QMeshEdge*)each_toolpath->GetEdgeList().GetNext(posEdge);


			QMeshNode* eNode = Edge->GetStartPoint();
			if (eNode == sNode) eNode = Edge->GetEndPoint();

			eNode->GetCoord3D(pp[0], pp[1], pp[2]); eNode->GetNormal(n[0], n[1], n[2]);
			toolpathFile << pp[0] << " " << pp[1] << " " << pp[2] << " " << n[0] << " " << n[1] << " " << n[2] << std::endl;

			sNode = eNode;
		}
		toolpathFile.close();
	}
	std::cout << "Finish output toolpath into : " << ".. / DataSet / TOOL_PATH /" << std::endl;

	//output initial and slimmed support layer
	for (int i = 0; i < layer_list.size(); i++) {

		QMeshPatch* each_layer = layer_list[i];

		std::string eachLayer_dir;
		if (each_layer->is_SupportLayer) {
			eachLayer_dir = CURVED_layer_dir + std::to_string(i) + "S.obj";
		}
		else {
			eachLayer_dir = CURVED_layer_dir + std::to_string(i) + ".obj";
		}


		std::ofstream layer_str(eachLayer_dir);
		int index = 0; double pp[3];
		for (GLKPOSITION posNode = each_layer->GetNodeList().GetHeadPosition(); posNode != nullptr;) {
			QMeshNode* node = (QMeshNode*)each_layer->GetNodeList().GetNext(posNode);
			node->GetCoord3D(pp[0], pp[1], pp[2]);
			layer_str << "v " << pp[0] << " " << pp[1] << " " << pp[2] << std::endl;
			index++; node->SetIndexNo(index);
		}
		for (GLKPOSITION posFace = each_layer->GetFaceList().GetHeadPosition(); posFace != nullptr;) {
			QMeshFace* face = (QMeshFace*)each_layer->GetFaceList().GetNext(posFace);
			layer_str << "f " << face->GetNodeRecordPtr(0)->GetIndexNo()
				<< " " << face->GetNodeRecordPtr(1)->GetIndexNo()
				<< " " << face->GetNodeRecordPtr(2)->GetIndexNo() << std::endl;
		}
		layer_str.close();
	}
	std::cout << "Finish output layers into : " << ".. / DataSet / CURVED_LAYER /" << std::endl;
}

QMeshPatch* FileIO::_getToolpath_with_CompatibleLayer_ind(
	int compatibleLayer_ind, PolygenMesh* toolPath, bool find_Support) {

	QMeshPatch* founded_toolpath = NULL;

	for (GLKPOSITION Pos = toolPath->GetMeshList().GetHeadPosition(); Pos;) {
		QMeshPatch* each_toolpath = (QMeshPatch*)toolPath->GetMeshList().GetNext(Pos);

		if (each_toolpath->compatible_layer_Index == compatibleLayer_ind) {
			if (each_toolpath->is_SupportLayer == find_Support) {
				if (!each_toolpath->isInstalled_toolpath) {
					founded_toolpath = each_toolpath;
					each_toolpath->isInstalled_toolpath = true;
					break;
				}
			}
		}
	}

	return founded_toolpath;
}

int FileIO::_getSplitNumber_with_CompatibleLayer_ind(
	int compatibleLayer_ind, PolygenMesh* toolPath, bool isSupport) {

	int splitNumber = 0;

	for (GLKPOSITION Pos = toolPath->GetMeshList().GetHeadPosition(); Pos;) {
		QMeshPatch* each_toolpath = (QMeshPatch*)toolPath->GetMeshList().GetNext(Pos);


		if (each_toolpath->compatible_layer_Index == compatibleLayer_ind) {
			if (each_toolpath->is_SupportLayer == isSupport) {

				splitNumber++;
			}
		}
	}

	return splitNumber;
}

//can only consider the initial layer toolpath
void FileIO::output_toolpath_compatible(PolygenMesh* toolPath) {

	std::string TOOLPATH_waypoint_dir = "../DataSet/tempUse/compatible_toolpath/";
	this->_remove_allFile_in_Dir(TOOLPATH_waypoint_dir);

	int min_CompatibleLayer_ind = 1000000; int max_CompatibleLayer_ind = -1000000;
	for (GLKPOSITION Pos = toolPath->GetMeshList().GetHeadPosition(); Pos;) {
		QMeshPatch* each_toolpath = (QMeshPatch*)toolPath->GetMeshList().GetNext(Pos);

		if (each_toolpath->compatible_layer_Index > max_CompatibleLayer_ind)
			max_CompatibleLayer_ind = each_toolpath->compatible_layer_Index;

		if (each_toolpath->compatible_layer_Index < min_CompatibleLayer_ind)
			min_CompatibleLayer_ind = each_toolpath->compatible_layer_Index;
	}

	for (int i = min_CompatibleLayer_ind; i <= max_CompatibleLayer_ind; i++) {
		std::vector<QMeshPatch*> compatible_patchSet =
			_collect_patches_withSame_compatibleIndex(toolPath, i, false);

		std::string eachToolpath_dir;
		eachToolpath_dir = TOOLPATH_waypoint_dir + std::to_string(i) + ".txt";
		std::ofstream toolpathFile(eachToolpath_dir);
		
		//output waypoints
		for (int i = 0; i < compatible_patchSet.size(); i++) {

			QMeshPatch* each_small_toolpath = compatible_patchSet[i];

			double pp[3]; double n[3];
			QMeshEdge* sEdge = (QMeshEdge*)each_small_toolpath->GetEdgeList().GetHead(); // the first Edge of Toolpath
			QMeshNode* sNode = sEdge->GetStartPoint();
			sNode->GetCoord3D(pp[0], pp[1], pp[2]); sNode->GetNormal(n[0], n[1], n[2]);
			toolpathFile << pp[0] << " " << pp[1] << " " << pp[2] << " " << n[0] << " " << n[1] << " " << n[2] << std::endl;

			for (GLKPOSITION posEdge = each_small_toolpath->GetEdgeList().GetHeadPosition(); posEdge != nullptr;) {
				QMeshEdge* Edge = (QMeshEdge*)each_small_toolpath->GetEdgeList().GetNext(posEdge);


				QMeshNode* eNode = Edge->GetStartPoint();
				if (eNode == sNode) eNode = Edge->GetEndPoint();

				eNode->GetCoord3D(pp[0], pp[1], pp[2]); eNode->GetNormal(n[0], n[1], n[2]);
				toolpathFile << pp[0] << " " << pp[1] << " " << pp[2] << " " << n[0] << " " << n[1] << " " << n[2] << std::endl;

				sNode = eNode;
			}	
		}
		toolpathFile.close();
	}
	std::cout << "Finish output toolpath into : " << ".. / DataSet / tempUse / compatible_toolpath /" << std::endl;
}

std::vector<QMeshPatch*> FileIO::_collect_patches_withSame_compatibleIndex(
	PolygenMesh* toolPath, int targetInd, bool find_Support) {

	std::vector<QMeshPatch*> compatible_patchSet;

	for (GLKPOSITION Pos = toolPath->GetMeshList().GetHeadPosition(); Pos;) {
		QMeshPatch* each_toolpath = (QMeshPatch*)toolPath->GetMeshList().GetNext(Pos);

		if (each_toolpath->compatible_layer_Index == targetInd) {
			if (each_toolpath->is_SupportLayer == find_Support) {
				
				compatible_patchSet.push_back(each_toolpath);
			}
		}
	}
	std::cout << "Find " << compatible_patchSet.size()
		<< " small patches in compatible layer " << targetInd << std::endl;
	return compatible_patchSet;
}



void FileIO::output_ScalarOrHeight_field(PolygenMesh* tet_Model, bool output_scalarField) {

	std::string model_Name = tet_Model->getModelName();
	QMeshPatch* tet_patch = (QMeshPatch*)tet_Model->GetMeshList().GetHead();
	std::string baseDir = "../DataSet/fabricationTest/test_ScalrOrHeightField/";

	char targetFilename[1024];
	if (output_scalarField) {
		std::sprintf(targetFilename, "%s%s%s", baseDir.c_str(), model_Name.c_str(), "_scalarField.txt");
		std::cout << "\nScalar field on original model is written into:\n" << targetFilename << std::endl;
	}
	else {
		std::sprintf(targetFilename, "%s%s%s", baseDir.c_str(), model_Name.c_str(), "_heightField.txt");
		std::cout << "\Height field on deformed model is written into:\n" << targetFilename << std::endl;
	}

	FILE* fp = fopen(targetFilename, "w");
	if (!fp)	return;

	for (GLKPOSITION Pos = tet_patch->GetNodeList().GetHeadPosition(); Pos;) {
		QMeshNode* thisNode = (QMeshNode*)tet_patch->GetNodeList().GetNext(Pos);

		if (thisNode->inner) continue;

		float rr, gg, bb;
		thisNode->GetColor(rr, gg, bb);

		if (output_scalarField) {

			std::fprintf(fp, "%f %f %f %f %f %f\n", 
				thisNode->initial_coord3D[0], thisNode->initial_coord3D[1], thisNode->initial_coord3D[2],
				rr, gg, bb);
		}
		else {
			std::fprintf(fp, "%f %f %f %f %f %f\n",
				thisNode->deformed_coord3D[0], thisNode->deformed_coord3D[1], thisNode->deformed_coord3D[2],
				rr, gg, bb);
		}
	}

	fclose(fp);
	std::cout << "--> Scalar/Height Field Write Finish!\n" << std::endl;
}


void FileIO::output_userWaypoints(PolygenMesh* waypointSet, std::string TOOLPATH_waypoint_dir,
	double xMove,double yMove, double zMove) {

	this->_remove_allFile_in_Dir(TOOLPATH_waypoint_dir);

	//output waypoints
	for (GLKPOSITION Pos = waypointSet->GetMeshList().GetHeadPosition(); Pos;) {
		QMeshPatch* each_toolpath = (QMeshPatch*)waypointSet->GetMeshList().GetNext(Pos);

		int i = each_toolpath->GetIndexNo();
		std::string eachToolpath_dir;
		if (each_toolpath->is_SupportLayer) {
			eachToolpath_dir = TOOLPATH_waypoint_dir + std::to_string(i) + "S.txt";
		}
		else {
			eachToolpath_dir = TOOLPATH_waypoint_dir + std::to_string(i) + ".txt";
		}


		std::ofstream toolpathFile(eachToolpath_dir);

		for (GLKPOSITION posNode = each_toolpath->GetNodeList().GetHeadPosition(); posNode != nullptr;) {
			QMeshNode* Node = (QMeshNode*)each_toolpath->GetNodeList().GetNext(posNode);
			
			toolpathFile << Node->m_printPos[0] - xMove << " "
						 << Node->m_printPos[1] - yMove << " "
						 << Node->m_printPos[2] - zMove << " "
						 << Node->m_printNor[0] << " "
						 << Node->m_printNor[1] << " "
						 << Node->m_printNor[2] << std::endl;	
		}
		toolpathFile.close();
	}
	std::cout << "Finish output toolpath into : " << TOOLPATH_waypoint_dir << std::endl;
}





