{
  description = "Collision avoidance for MPC";

  inputs = {
    gepetto.url = "github:gepetto/nix";
    flake-parts.follows = "gepetto/flake-parts";
    systems.follows = "gepetto/systems";
  };

  outputs =
    inputs:
    inputs.flake-parts.lib.mkFlake { inherit inputs; } (
      { lib, ... }:
      {
        systems = import inputs.systems;
        imports = [
          inputs.gepetto.flakeModule
          {
            flakoboros = {
              extraDevPyPackages = [ "colmpc" ];
              overrideAttrs.colmpc = _: {
                src = lib.fileset.toSource {
                  root = ./.;
                  fileset = lib.fileset.unions [
                    ./examples
                    ./include
                    ./python
                    ./src
                    ./tests
                    ./CMakeLists.txt
                    ./package.xml
                    ./pyproject.toml
                  ];
                };
              };
            };
          }
        ];
      }
    );
}
