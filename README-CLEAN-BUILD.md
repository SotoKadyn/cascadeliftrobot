# Clean VEX Build and Download

Use this sequence whenever you change robot code. The VEX extension's regular
Build and Download action can use existing build outputs; **C++ Rebuild**
cleans them first so every source file is compiled again.

## Reliable build and upload

1. Open this repository's project folder in VS Code and save your changes
   (`Ctrl+K`, then `S`, or **File > Save All**).
2. Confirm the VEX extension shows the intended project,
   **TungTungTungSacool**, and **Slot 8**. Connect the V5 Brain and check that
   the extension recognizes it.
3. Open the Command Palette with `Ctrl+Shift+P`, search for
   **VEX | Project: C++ Rebuild**, and run it. This runs the VEX extension's
   clean step followed by a full build.
4. Check the VEX build output. A successful rebuild should show `clean project`,
   compilation of the C++ files (`CXX ...`), linking of
   `build/TungTungTungSacool.elf`, and no compiler errors or nonzero exit code.
   If it reports **Build Failed**, fix the reported error before uploading.
5. After the rebuild succeeds, click the VEX status-bar **Build and Download**
   button. Confirm the selected project is still **TungTungTungSacool** and the
   selected slot is **8**. Wait for the download to finish; the VEX log should
   report `Downloading User Program` followed by `Finished`.
6. On the Brain, select and run the program in **Slot 8** (or use the VEX
   extension's **Play Program** button). Make sure the Brain is not running an
   older program from another slot.

Repeat steps 3–6 after every code change. Do not treat `make: Nothing to be done
for 'all'.` as proof that a full rebuild occurred; it means the build system
reused its current outputs. The extension's **C++ Rebuild** command avoids
relying on those incremental outputs.

## If something fails

- Read the first compiler error in the VEX build output; the final
  `make process closed with exit code` message alone does not identify the cause.
- If the build succeeds but the robot appears unchanged, verify the download
  completed, then confirm and run Slot 8 on the Brain.
- A successful build and download only verify the program was built and sent to
  the Brain. They do not verify motor wiring, port assignments, or hardware
  compatibility.
- Prefer the VEX extension commands over running `make` in a regular terminal;
  the extension supplies the project's VEX SDK and toolchain environment.
