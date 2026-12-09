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

## Compiler

```
cargo run --release -p stormsheet      # lancer l'application
cargo test --workspace                 # tests
powershell -File installer/build.ps1   # application + installateur dans dist/
```

Architecture : voir [ARCHITECTURE.md](ARCHITECTURE.md).
