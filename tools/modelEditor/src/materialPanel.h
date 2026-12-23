#pragma once

#include <core/model/modelDrawData.h>

#include <string>
#include <vector>

class EditableModel;

// The popups that change a material and make a new one
class MaterialPanel
{
public:
	explicit MaterialPanel( EditableModel& model )
	    : m_Model( model )
	{
	}

	static const char* GetSlotLabel( const std::string& slot );

	// Note: The model's own materials and its libraries', the first one empty for none
	std::vector<std::string> GetChoices() const;

	// Note: The engine's default and error materials can't be edited
	void RequestEdit( const std::string& materialName );

	// Note: For that sub-mesh, in a .mtl of its own in the materials of the model's folder
	void RequestNew( int bone, int subMeshIndex );

	void DrawEditPopup( float displayScale );

	// Note: True once it is made, and its edit popup opens next
	bool DrawNewPopup();

private:
	// Note: Library materials are written to their .mtl straight away, model ones are an undo step
	bool ApplyEdit();
	bool ApplyEditToModel();
	bool Create();
	bool CanCreate( const std::string& name ) const;

	void DrawSource() const;

	EditableModel& m_Model;

	// Note: The model's material, or the library named here
	bool         m_bEditRequested = false;
	MaterialData m_Edited;
	bool         m_bEditingModelMaterial = false;
	std::string  m_EditedLibrary;

	bool m_bNewRequested = false;
	char m_NewName[64]   = {};
	int  m_NewBone       = -1;
	int  m_NewSubMesh    = -1;
};
