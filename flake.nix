{
  description = "Xilinx QEMU for Space Cubics SC-OBC v1 (Versal + safety processor)";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    qemu-devicetrees = {
      url = "github:spacecubics/qemu-devicetrees/scobc-v1";
      flake = false;
    };
  };

  outputs = { self, nixpkgs, qemu-devicetrees }:
    let
      systems = [ "x86_64-linux" "aarch64-linux" ];
      forAllSystems = f: nixpkgs.lib.genAttrs systems
        (system: f nixpkgs.legacyPackages.${system});

      # aarch64: Versal APU/RPU, microblazeel: Versal PMC/PSM,
      # riscv32: SC-OBC safety processor (Versal Gen 2 ASU based)
      targets = [ "aarch64-softmmu" "microblazeel-softmmu" "riscv32-softmmu" ];
    in
    {
      packages = forAllSystems (pkgs:
        let
          inherit (pkgs) lib;

          # Meson subprojects that the build requires but would otherwise
          # be downloaded; revisions match subprojects/*.wrap.
          fetchSubproject = repo: rev: hash: pkgs.fetchFromGitLab {
            owner = "qemu-project";
            inherit repo rev hash;
          };
          keycodemapdb = fetchSubproject "keycodemapdb"
            "f5772a62ec52591ff6870b7e8ef32482371f22c6"
            "sha256-GbZ5mrUYLXMi0IX4IZzles0Oyc095ij2xAsiLNJwfKQ=";
          softfloat = fetchSubproject "berkeley-softfloat-3"
            "b64af41c3276f97f0e181920400ee056b9c88037"
            "sha256-Yflpx+mjU8mD5biClNpdmon24EHg4aWBZszbOur5VEA=";
          testfloat = fetchSubproject "berkeley-testfloat-3"
            "e7af9751d9f9fd3b47911f51a5cfd08af256a9ab"
            "sha256-inQAeYlmuiRtZm37xK9ypBltCJ+ycyvIeIYZK8a+RYU=";
        in
        rec {
          # The vendored subprojects laid out as meson expects them, with
          # the packagefiles overlays applied.
          subprojects = pkgs.runCommand "xlnx-qemu-subprojects" { } ''
            mkdir -p $out
            cp -r ${keycodemapdb} $out/keycodemapdb
            cp -r ${softfloat} $out/berkeley-softfloat-3
            cp -r ${testfloat} $out/berkeley-testfloat-3
            chmod -R u+w $out
            cp -r ${./subprojects/packagefiles}/berkeley-softfloat-3/. $out/berkeley-softfloat-3/
            cp -r ${./subprojects/packagefiles}/berkeley-testfloat-3/. $out/berkeley-testfloat-3/
          '';

          qemu = pkgs.stdenv.mkDerivation {
            pname = "xlnx-qemu-scobc";
            version = lib.fileContents ./VERSION;

            src = lib.cleanSourceWith {
              src = ./.;
              filter = path: _type:
                !(lib.hasPrefix "build" (baseNameOf path))
                && !(lib.hasSuffix ".nix" path)
                && baseNameOf path != "flake.lock";
            };

            nativeBuildInputs = with pkgs; [
              meson ninja pkg-config perl flex bison dtc
              # meson in the python env so mkvenv uses the Nix-patched one
              # instead of the bundled wheel, which strips RPATHs on install
              (python3.withPackages (ps: [ ps.distlib ps.meson ]))
            ];

            buildInputs = with pkgs; [
              glib zlib pixman dtc libslirp libgcrypt
            ];

            postPatch = ''
              cp -r ${subprojects}/. subprojects/
              chmod -R u+w subprojects
              patchShebangs scripts
            '';

            dontUseMesonConfigure = true;
            dontAddStaticConfigureFlags = true;
            dontAddDisableDepTrack = true;
            configurePlatforms = [ ];

            preConfigure = ''
              mkdir build
              cd build
            '';
            configureScript = "../configure";
            configureFlags = [
              "--target-list=${lib.concatStringsSep "," targets}"
              "--disable-download"
              "--disable-werror"
              "--disable-docs"
              "--enable-fdt=system"
              "--enable-slirp"
              "--enable-gcrypt"
            ];

            enableParallelBuilding = true;

            meta = {
              description = "Xilinx QEMU with Space Cubics SC-OBC v1 models";
              homepage = "https://github.com/Xilinx/qemu";
              license = lib.licenses.gpl2Plus;
              platforms = lib.platforms.linux;
              mainProgram = "qemu-system-aarch64";
            };
          };

          dtbs = pkgs.stdenv.mkDerivation {
            pname = "qemu-devicetrees-scobc";
            version = qemu-devicetrees.shortRev or "dirty";
            src = qemu-devicetrees;

            nativeBuildInputs = with pkgs; [ dtc python3 ];
            enableParallelBuilding = true;

            installPhase = ''
              runHook preInstall
              find LATEST -name '*.cd' -delete -o -name '*.dts.i' -delete
              mkdir -p $out
              cp -r LATEST $out/
              runHook postInstall
            '';
          };

          default = qemu;
        });

      devShells = forAllSystems (pkgs:
        let
          pkgs' = self.packages.${pkgs.system};
        in
        {
        default = pkgs.mkShell {
          inputsFrom = [ pkgs'.qemu ];
          packages = with pkgs; [ gdb ];
          QEMU_DTBS = "${pkgs'.dtbs}/LATEST";
          shellHook = ''
            # Populate the (gitignored) subprojects so --disable-download works
            top=$(git rev-parse --show-toplevel 2>/dev/null || pwd)
            for d in ${pkgs'.subprojects}/*; do
              if [ ! -e "$top/subprojects/$(basename $d)" ]; then
                cp -r "$d" "$top/subprojects/"
                chmod -R u+w "$top/subprojects/$(basename $d)"
              fi
            done
            echo "Hardware DTBs: $QEMU_DTBS"
            echo "Configure: mkdir -p build && cd build && ../configure --target-list=${nixpkgs.lib.concatStringsSep "," targets} --enable-fdt=system --disable-download --disable-werror"
          '';
        };
      });
    };
}
