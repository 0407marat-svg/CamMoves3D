set(target_base_name cammoves.grab)
set(target_platforms windows macos linux)
set(target_settings [=[
{
  "apis" : ["cinema.framework", "core.framework", "image.framework"],
  "c4d" : true,
  "moduleid" : "kz.maratj.cammoves3d.grab",
  "stylecheck.level" : 0,
  "type" : "DLL"
}
]=])
set(enable_rtti OFF)
set(enable_exception_handling OFF)
set(source_directories source)
MaxonTargets_ProcessCinemaTargetVars()
