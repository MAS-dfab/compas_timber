# This copy of compas_timber

For the MAS joint editor. Branch `mas-joinery`, made from the branch `rotational-joints` of
[compas_timber](https://github.com/gramaziokohler/compas_timber) at `25ec6459` (23 December 2026).

Anja Kunic's branch has processings and geometry that no release has: `FreeSurface`, curved `FreeContour`s and most of
BTLx 2.3. We keep all of that, and take out her two joints, `XRotationalLapJoint` and `TRotationalTenonMortiseJoint`,
with their guides, examples and tests. They are examples to be made with the joint editor, not part of the library.

Her files are still in the history: `git show 25ec6459:src/compas_timber/connections/x_rotational_lap.py`.

The version is `3.0.2+mas1`, to tell it from a release. Raise the last number with every change that goes to students.

To build the wheel that the joint editor carries:

    pip install invoke compas_invocations2 grpcio-tools mypy-protobuf build
    invoke pre-build
    python -m build --wheel
