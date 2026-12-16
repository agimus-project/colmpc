{
  description = "Collision avoidance for MPC";

  inputs.gepetto.url = "github:gepetto/nix";

  outputs =
    inputs:
    inputs.gepetto.lib.mkFlakoboros inputs (
      { lib, ... }:
      {
        extraDevPyPackages = [ "colmpc" ];
        # the examples run as unit tests: examples/param_parsers.py reads scenes.yaml
        pyOverrideAttrs.colmpc =
          { drv-prev, python-final, ... }:
          {
            checkInputs = drv-prev.checkInputs ++ [ python-final.pyyaml ];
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
