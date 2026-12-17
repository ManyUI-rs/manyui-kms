{
  description = "manyui-kms: KMS platform for ManyUI (checks)";

  inputs.nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";

  outputs =
    { self, nixpkgs }:
    let
      system = "x86_64-linux";
      pkgs = nixpkgs.legacyPackages.${system};
      crate = pkgs.rustPlatform.buildRustPackage {
        pname = "manyui-kms";
        version = "0.0.0";
        src = pkgs.lib.cleanSource ./.;
        cargoLock.lockFile = ./Cargo.lock;
        nativeBuildInputs = [ pkgs.pkg-config ];
        buildInputs = [ pkgs.libxkbcommon ];
        # Tests use doubles only: no device, console or VM.
        cargoTestFlags = [ "--workspace" ];
        cargoBuildFlags = [ "--workspace" ];
        doCheck = true;
        # The keymaps the keyboard tests compile.
        XKB_CONFIG_ROOT = "${pkgs.xkeyboard_config}/share/X11/xkb";
      };
      cargoCheck =
        name: command: extraInputs:
        crate.overrideAttrs (old: {
          pname = "manyui-kms-${name}";
          nativeBuildInputs = old.nativeBuildInputs ++ extraInputs;
          buildPhase = ''
            runHook preBuild
            ${command}
            runHook postBuild
          '';
          doCheck = false;
          installPhase = "touch $out";
        });
    in
    {
      packages.${system}.default = crate;
      checks.${system} = {
        tests = crate;
        clippy = cargoCheck "clippy" "cargo clippy --workspace --all-targets --offline -- -D warnings" [ pkgs.clippy ];
        fmt = cargoCheck "fmt" "cargo fmt --all --check" [ pkgs.rustfmt ];
      };
    };
}
