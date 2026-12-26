#pragma once

#include "animationFiles.h"
#include "editableModelSource.h"

#include <core/model/modelDefinition.h>
#include <core/model/modelDrawData.h>
#include <core/model/modelSource.h>

#include <functional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

class Model;

// The model that is being edited, with undo. Its definition, draw data and GPU model are made again after every change
class EditableModel
{
public:
	// Note: Each step has a whole copy of the source, which is a few MB for a large model
	static constexpr u64 kMaxUndoSteps = 16;

	EditableModel();
	~EditableModel();

	EditableModel( const EditableModel& )            = delete;
	EditableModel& operator=( const EditableModel& ) = delete;

	// Note: Loads a .gmodel, the editor's own file, and starts a new undo history. When it fails, the current model stays
	bool Load( std::string_view path );

	// Note: Like Load, for an .obj or .fbx. The model has no .gmodel until it is saved
	bool Import( std::string_view path );

	void Clear();

	// Note: Save writes to the .gmodel that was last loaded or saved. SaveAs adds .gmodel to a path without extension
	bool Save();
	bool SaveAs( std::string_view path );

	// Note: Writes an .obj or .fbx by the extension of the path, and an .fbx without one. It doesn't count as saving the model
	// An .fbx only has the clips with bClips, to take them to another program
	bool Export( std::string_view path, bool bClips );

	// Note: Writes only the .skel and the .clips. The others write them too, as the model needs them
	bool SaveClips();

	// Note: Undo goes back to the skeleton and the clips that it had
	bool UseSkeleton( const std::string& name );
	bool UseClips( const std::string& name );

	// Note: The model gets its own file, which is made when it is saved. A new skeleton keeps the bones. New clips start empty without bKeepClips
	bool MakeNewSkeleton( const std::string& name );
	bool MakeNewClips( const std::string& name, bool bKeepClips );

	std::vector<std::string> GetSkeletonNames() const { return m_AnimationFiles.GetSkeletonNames( GetPath() ); }
	std::vector<std::string> GetClipsNames() const { return m_AnimationFiles.GetClipsNames( m_Source.skeletonName, GetPath() ); }

	// Note: Whether saving writes the .skel
	bool IsSkeletonChanged() const { return m_bSkeletonChanged; }

	// Note: Other models share a skeleton that is saved, so an edit can't change it until this is on. While it is locked, new bones are only of the
	// model, and an edit that would change it does nothing and leaves here what it was
	bool                     HasSkeletonFile() const { return m_bHasSkeletonFile; }
	bool                     IsSkeletonLocked() const { return m_bHasSkeletonFile && !m_bEditSkeleton; }
	void                     SetEditSkeleton( bool bEdit ) { m_bEditSkeleton = bEdit; }
	std::string              TakeLockedEdit() { return std::exchange( m_LockedEdit, "" ); }
	std::vector<std::string> FindSkeletonUsers() const { return m_AnimationFiles.FindSkeletonUsers( m_Source, GetPath() ); }

	bool IsModified() const { return m_bModified; }

	// Note: edit returns false when it didn't change anything, and then there is no undo step
	bool Apply( std::string_view label, const std::function<bool( EditableModelSource& )>& edit );

	// Note: It isn't an edit, so it can't be undone and doesn't need saving. The same mesh in the undo steps changes too
	void SetMeshHidden( u32 meshIndex, bool bHidden );

	// Note: Like Apply and UpdateLiveEdit, but they don't make the drawn model again, as only the first joint changes it
	bool ApplyToCollider( std::string_view label, const std::function<bool( ColliderData& )>& edit );
	void UpdateLiveCollider( const std::function<void( ColliderData& )>& edit );

	// Note: All the edits until EndGroup are one undo step, with the label of the first one
	void BeginGroup();
	void EndGroup();

	// Note: For an edit of many frames, like a drag of the gizmo, which is one undo step
	void BeginLiveEdit( std::string_view label );
	bool UpdateLiveEdit( const std::function<void( EditableModelSource& )>& edit );
	void EndLiveEdit();
	bool IsLiveEditing() const { return m_bLiveEditing; }

	bool               CanUndo() const { return !m_UndoSteps.empty(); }
	bool               CanRedo() const { return !m_RedoSteps.empty(); }
	const std::string& GetUndoLabel() const;
	const std::string& GetRedoLabel() const;
	bool               Undo();
	bool               Redo();

	// Note: The index that a bone has after the last edit, undo or redo, as they keep the bones in order. For what remembers a bone, like the
	// selection. The edit itself adds bones at the end
	u32  GetNewBone( u32 bone ) const { return bone < m_NewBones.size() ? m_NewBones[bone] : bone; }
	bool HaveBonesMoved() const { return !m_NewBones.empty(); }

	bool IsEmpty() const { return m_Source.IsEmpty(); }

	const EditableModelSource& GetSource() const { return m_Source; }
	const ModelDrawData&       GetDrawData() const { return m_DrawData; }

	// Note: The bones that the model is drawn with. Empty when nothing moves the model
	const SkeletonData& GetSkeletonData() const { return m_Definition.skeletonData; }
	const DofData&      GetDofData() const { return m_Definition.dofData; }

	const ModelSource::Lookups& GetLookups() const { return m_Lookups; }
	u64                         GetEdgeCount() const { return m_EdgeCount; }

	// Note: Changes each time the model does, to know when to compute again what depends on it
	u64 GetRevision() const { return m_Revision; }

	// Note: The mesh on a bone, or -1. The editor shows both as one row, so a bone has one mesh at most
	int                GetBoneMesh( int bone ) const;
	const PolygonMesh* GetBoneGeometry( int bone ) const;

	const std::string& GetName() const { return m_Name; }
	const std::string& GetSourcePath() const { return m_SourcePath; }
	const std::string& GetExportPath() const { return m_ExportPath; }

	// Note: The assets folder that has the file of the model, or the project's one for a new model
	std::string GetFolder() const;

	// Note: The .gmodel, or the file it was imported from without one. Empty for a new model
	const std::string& GetPath() const { return m_SourcePath.empty() ? m_ExportPath : m_SourcePath; }

	const shared<Model>& GetGpuModel() const { return m_GpuModel; }

private:
	struct Step
	{
		std::string         label;
		EditableModelSource source;

		// Note: Where the edit moved each bone. Empty when none moved
		std::vector<u32> newBones;
	};

	// Note: Needs the OpenGL context
	bool Rebuild( bool bCountEdges = true );
	void ReleaseGpuModel();

	void WarnAboutObjLosses() const;
	void WarnAboutUnsavedClips() const;

	// Note: Whether the .skel is as in the model, after it is opened, edited or saved
	void UpdateSkeletonState();

	// Note: Sets a new model, without undo history. Rebuild has to make its GPU model after it
	void Replace( EditableModelSource source, const std::string& path );
	void PushUndoStep( Step step );

	AnimationFiles       m_AnimationFiles;
	EditableModelSource  m_Source;
	ModelDefinition      m_Definition;
	ModelDrawData        m_DrawData;
	ModelSource::Lookups m_Lookups;
	u64                  m_EdgeCount = 0;
	u64                  m_Revision  = 0;
	std::vector<u32>     m_NewBones;
	bool                 m_bSkeletonChanged = false;
	bool                 m_bHasSkeletonFile = false;
	bool                 m_bEditSkeleton    = false;
	std::string          m_LockedEdit;

	std::string   m_Name;
	std::string   m_SourcePath;
	std::string   m_ExportPath; // Note: The file that was imported or last exported, which Export starts with
	shared<Model> m_GpuModel;

	std::vector<Step> m_UndoSteps;
	std::vector<Step> m_RedoSteps;

	bool m_bGrouping     = false;
	bool m_bGroupStarted = false;

	bool m_bLiveEditing = false;
	Step m_LiveEditStep;
	bool m_bModified = false;
};
