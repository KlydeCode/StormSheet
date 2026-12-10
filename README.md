# StormSheet

Application de bureau (Rust, egui) pour dessiner des schémas électroniques et les simuler en temps réel.

- Simulation analogique et logique en direct (MNA, Newton, pas adaptatif), courant animé, tensions et courants de chaque broche.
- Oscilloscope intégré, sondes, FFT.
- Bibliothèque de plus de 250 références réelles (diodes, transistors, MOSFET, régulateurs, condensateurs, triacs, fusibles, transformateurs…) avec leurs limites, import de modèles SPICE.
- Limites des composants (tension, courant, puissance, électrolytique inversé) : alertes de dépassement en rouge sur le composant et dans la liste des problèmes.
- Format de fichier `.storm`, sauvegarde automatique, thèmes sombre et clair.

## Installation (Windows)

Télécharger `StormSheet-<version>-setup.exe` depuis la page [Releases](https://github.com/KlydeCode/StormSheet/releases) et l'exécuter. Aucun droit administrateur n'est nécessaire : l'application s'installe dans `%LOCALAPPDATA%\Programs\StormSheet`, avec des raccourcis dans le menu Démarrer et sur le Bureau, et s'ouvre en double-cliquant sur un fichier `.storm`. Elle se désinstalle depuis « Applications installées ».

Une version portable (`StormSheet-<version>-portable.exe`) est aussi disponible.

## Installation (Linux, x86_64 et aarch64)

- **Archive** : télécharger `StormSheet-<version>-linux-<arch>.tar.gz`, l'extraire et lancer `./install.sh`. Sans droits root : l'application s'installe dans `~/.local/bin`, avec une entrée dans le menu des applications et l'association des fichiers `.storm`. `./install.sh --uninstall` la retire.
- **AppImage** : `StormSheet-<version>-<arch>.AppImage`, un seul fichier à rendre exécutable (`chmod +x`) puis lancer.
- **Arch Linux** : `cd installer/linux && makepkg -si` (paquet `stormsheet`, compilé depuis les sources).

## Compiler

```
cargo run --release -p stormsheet      # lancer l'application
cargo test --workspace                 # tests
powershell -File installer/build.ps1   # application + installateur dans dist/
installer/linux/build.sh --arch all --appimage   # Linux x86_64 + aarch64 : archives et AppImage dans dist/
```

Architecture : voir [ARCHITECTURE.md](ARCHITECTURE.md).
