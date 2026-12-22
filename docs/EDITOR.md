# Aether Studio v0.7 authoring guide
Launch build/v09/aether_studio.exe. The left native Win32 panel contains an environment dropdown, a flat object list, inspector, authoring buttons, playback and profiling. The OpenGL core viewport displays the active scene. The eight original demonstrations are retained; scene 9 is an editable sandbox.

## Edit a scene
1. Select Editable Scene (9). It starts paused with a sphere and box.
2. Add box or sphere; click an object or select it in the list. The selected object is highlighted.
3. Set name, position X/Y/Z, half-size X/Y/Z (sphere uses X radius) and mass; 0 means static. Click Apply. Physics velocities are reset to zero when editing a body.
4. Delete removes the entity, its rigid body and any incident joints. Surviving Scene entity IDs remain valid even when World body indices move.
5. Play/Pause, T single step while paused, and Reset scene. Clicking a body in scene 9 pauses so fields can be edited. The inspector does not overwrite text inputs as simulation runs.
6. Save as... opens a file dialog; choose a new .aether file or confirm overwrite. Load scene... loads a validated document into the editable sandbox and starts paused. Saving/loading does not publish files.

The versioned text scene format stores gravity, ground enable, entity names, shape, transform, color, mass, restitution, friction, velocities, and joints. It is not a binary replay snapshot: accrued forces, solver state and original entity IDs are not preserved. New entity IDs are assigned when loading a Scene; clear selection. Malformed/unsupported documents are rejected before replacing the active scene. File parser limits scene to 10k entities/50k joints; user-provided names are limited to 1024 characters at load.

7. Undo/Redo restore up to 32 previous authoring snapshots. Add, delete, Apply and Load are transactions. Undo restores the full scene at the last edit (including its physical state); it is not frame-by-frame rewind. A new edit clears redo; Reset clears history. Selection is cleared after restore.

### Profiler
FPS is measured wall-clock frame rate. Host ms/step includes CPU simulation/dispatch overhead; for GPU particles it is **CPU dispatch cost, not GPU elapsed time**. Body count, candidate pairs, contacts and joints come from World statistics, not draw counts. The panel is a functional prototype with a flat object list, not a full scene hierarchy, gizmo, prefab, material or asset editor.

### Manual test checklist
- Verify dropdown and all nine views, orbit/zoom, pause/reset.
- Add sphere and box, change position/size/mass, verify geometry and movement.
- Delete non-last body, check the other body stays in the list and can be selected.
- Save a scene to a test path, change it, load it, confirm restored properties.
- Edit while paused; then play. Observe profiler and scene behavior.
- Test invalid fields (negative mass/extent, nonnumbers) and malformed input; status reports errors.
- For automation, run aether_studio.exe --smoke (hidden viewport, nine scenes + add/apply/delete/undo/redo commands) and aether_tests.exe (scene serialization and ID-remap tests).

Scene v0.9 writes format version 2 with drive parameters/reference axes; accepts version 1. The tenth scene is a physical robot demonstration, not an editable robot builder.
