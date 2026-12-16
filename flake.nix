{
  description = "Collision avoidance for MPC";

  inputs.gepetto.url = "github:gepetto/nix";

  outputs =
    inputs:
    inputs.gepetto.lib.mkFlakoboros inputs (
      { lib, ... }:
      {
        extraDevPyPackages = [ "colmpc" ];
        # for the examples: `nix run . -- examples/<example>.py`
        extraPyPackages = [
          "meshcat"
          "mim-solvers"
          "pyyaml"
          "tkinter"
        ];
        # the examples run as unit tests: param_parsers.py reads scenes.yaml,
        # visualizer.py imports meshcat and simulation.py tkinter
        pyOverrideAttrs.colmpc =
          { drv-prev, python-final, ... }:
          {
            checkInputs = drv-prev.checkInputs ++ [
              python-final.meshcat
              python-final.pyyaml
              python-final.tkinter
            ];
          };
        overrideAttrs.colmpc = {
          src = lib.fileset.toSource {
            root = ./.;
            fileset = lib.fileset.unions [
              ./CMakeLists.txt
              ./examples
              ./include
              ./package.xml
              ./pyproject.toml
              ./python
              ./src
              ./tests
            ];
          };
        };
      }
    );
}
