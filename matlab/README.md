# MATLAB interface

MATLAB calls the Python `armctl` package directly via the built-in `py.`
interface, so the library is written once in Python and reused here.

## Setup
1. Install `armctl` in a Python environment whose version your MATLAB release
   supports (run `pyenv` in MATLAB to see/set the interpreter — supported
   Python versions vary by MATLAB release, so verify yours).
2. Point MATLAB at it: `pyenv('Version', '/path/to/python')`.
3. Add this `matlab/` folder to your MATLAB path. The `+armctl` folder is a
   MATLAB package namespace, so call `armctl.connectArm(...)`.

For large data, prefer doing the heavy transfer/processing on the Python side and
returning compact results to MATLAB to avoid costly marshaling.
