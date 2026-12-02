#pragma once

#include <gfx/model/modelData.h>
#include <gfx/model/modelAsset.h>

#include <functional>
#include <string>
#include <string_view>
#include <vector>

class Model;

// The asset being edited, its draw data and GPU model rebuilt after every change, with undo
class EditableModel
{
public:
	// Note: Each keeps a whole copy of the asset, a few MB for Sponza
	static constexpr u64 kMaxUndoSteps = 16;

	EditableModel() = default;
	~EditableModel();

	EditableModel( const EditableModel& )            = delete;
	EditableModel& operator=( const EditableModel& ) = delete;

	// Note: Keeps the current model when it fails, starts a new undo history
	bool Import( std::string_view path );

	void Clear();

	// Note: By the path's extension, or the format the model came from
	bool Save();
	bool SaveAs( std::string_view path );

	bool IsModified() const { return m_bModified; }

	// Note: edit returns false when it changed nothing, then no undo step is kept
	bool Apply( std::string_view label, const std::function<bool( ModelAsset& )>& edit );

	// Note: Many frames of an edit, like a gizmo drag, kept as one undo step
	void BeginLiveEdit( std::string_view label );
	bool UpdateLiveEdit( const std::function<void( ModelAsset& )>& edit );
	void EndLiveEdit();
	bool IsLiveEditing() const { return m_bLiveEditing; }

	bool               CanUndo() const { return !m_UndoSteps.empty(); }
	bool               CanRedo() const { return !m_RedoSteps.empty(); }
	const std::string& GetUndoLabel() const;
	const std::string& GetRedoLabel() const;
	bool               Undo();
	bool               Redo();

	bool IsEmpty() const { return m_Asset.IsEmpty(); }

	const ModelAsset&          GetAsset() const { return m_Asset; }
	const ModelData&           GetDrawData() const { return m_DrawData; }
	const ModelAsset::Lookups& GetLookups() const { return m_Lookups; }
	u64                        GetEdgeCount() const { return m_EdgeCount; }

	// Note: The editor shows a bone and the mesh it carries as one row, so it keeps at most one mesh per bone, -1 for none
	int                GetBoneMesh( int bone ) const;
	const PolygonMesh* GetBoneGeometry( int bone ) const;

	const std::string&   GetName() const { return m_Name; }
	const std::string&   GetSourcePath() const { return m_SourcePath; }
	const shared<Model>& GetGpuModel() const { return m_GpuModel; }

private:
	struct Step
	{
		std::string label;
		ModelAsset  asset;
	};

	// Note: Needs the OpenGL context
	bool Rebuild( bool bCountEdges = true );
	void ReleaseGpuModel();

	void WarnAboutObjLosses() const;
	void PushUndoStep( Step step );

	ModelAsset          m_Asset;
	ModelData           m_DrawData;
	ModelAsset::Lookups m_Lookups;
	u64                 m_EdgeCount = 0;

	std::string   m_Name;
	std::string   m_SourcePath;
	shared<Model> m_GpuModel;

	std::vector<Step> m_UndoSteps;
	std::vector<Step> m_RedoSteps;

	bool m_bLiveEditing = false;
	Step m_LiveEditStep;
	bool m_bModified = false;
};
