#pragma once

#include <core/model/modelDrawData.h>

#include <string>
#include <vector>

class EditableModel;

// The popups to edit a material and to make a new one
class MaterialPanel
{
public:
	explicit MaterialPanel( EditableModel& model )
	    : m_Model( model )
	{
	}

	static const char* GetSlotLabel( const std::string& slot );

	// Note: The names of the model's own materials and the ones of its libraries. The first name is empty, for no material
	std::vector<std::string> GetChoices() const;

	// Note: Does nothing for the engine's default and error materials, which can't be edited
	void RequestEdit( const std::string& materialName );

	// Note: Makes a material for that sub-mesh, in its own .mtl file in the assets folder of the model
	void RequestNew( int bone, int subMeshIndex );

	void DrawEditPopup( float displayScale );

	// Note: Returns true when the material is made. The popup to edit it opens next
	bool DrawNewPopup();

private:
	// Note: A material of a library is written to its .mtl at once. One of the model is an undo step
	bool ApplyEdit();
	bool ApplyEditToModel();
	bool Create();
	bool CanCreate( const std::string& name ) const;

	void DrawSource() const;

	EditableModel& m_Model;

	// Note: The material is in this library, or in the model when the name is empty
	bool         m_bEditRequested = false;
	MaterialData m_Edited;
	bool         m_bEditingModelMaterial = false;
	std::string  m_EditedLibrary;

	bool m_bNewRequested = false;
	char m_NewName[64]   = {};
	int  m_NewBone       = -1;
	int  m_NewSubMesh    = -1;
};
