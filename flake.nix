{
  description = "Collision avoidance for MPC";

  inputs.gepetto.url = "github:gepetto/nix";

  outputs =
    inputs:
    inputs.gepetto.lib.mkFlakoboros inputs (
      { lib, ... }:
      {
        extraDevPyPackages = [ "colmpc" ];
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
