# polyscope/

The robot side of the Universal Robots backend: `armctl_lib.script`, the URScript that
implements armctl's register protocol. This is the file you copy to the controller. Its
header holds the register map and the reasoning.

## The pendant program

The script does not run by itself. A small program on the pendant, named `armctl`, loads
it and calls its entry point. In Polyscope's program tree it reads:

```
 Program
   BeforeStart
     Script: armctl_lib.script
   Robot Program
     armctl_main()
```

That is the whole program. What to take from it:

- **The program is only a launcher.** It has two nodes and no logic of its own. All
  behaviour lives in `armctl_lib.script`.
- **BeforeStart loads the library.** `Script: armctl_lib.script` is a Script node of type
  *File* pointing at `/programs/armctl_lib.script`. Running it defines the script's
  globals, functions and motion thread before anything moves.
- **Robot Program makes one call.** `armctl_main()` is a Script node of type *Line*. The
  function never returns: it polls the registers every controller cycle and runs the
  commands Python sends.
- **Nothing else belongs in the tree.** No Thread nodes, no variable assignments, no
  waypoints. If your own program's tree shows more than these two nodes, rebuild it.

Two consequences:

- Updating the robot means replacing one file (`scripts/deploy_polyscope.py`) and
  reloading the program. The pendant program itself never needs rebuilding.
- The program is named `armctl`, not `armctl_lib`. Polyscope writes
  `<program>.script` beside the program on every save, so a program sharing the
  library's name would overwrite the deployed file.

The pendant program is not stored in this repository: a saved `.urp` carries the
robot's serial number and calibration, so build it by hand from the tree above.

Setup steps are in [docs/getting_started.md](../docs/getting_started.md).
