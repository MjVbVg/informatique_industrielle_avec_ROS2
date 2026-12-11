# five_bars_control

Package ROS 2 qui fait dessiner le système 5 barres (simulation MuJoCo ou robot réel).

## Noeuds

- `pen_controller` : position du stylo (`/pen_target`) -> angles des moteurs (modèle géométrique inverse)
- `writer` : écrit « INSA » à partir des points de `config/insa.yaml`
- `drawer` : dessine un cercle
- `pen_trace` : affiche le trajet du stylo dans RViz

## Lancer (dans le conteneur Docker)

```bash
cd /ws
colcon build
source install/setup.bash
ros2 launch five_bars_control write.launch.py   # écrire INSA
ros2 launch five_bars_control draw.launch.py    # dessiner un cercle
```

## Tests

```bash
colcon test --packages-select five_bars_control
colcon test-result --verbose
```

## Documentation complète

Voir les pages 6 à 11 de la documentation du projet qui a été ajouté et modifié par MARCUZZI Johan, VERNET Benjamin, VOGT Gabin
(`doc/sphinx/source/p00_5_bars_system_pencil_holder_with_rpi_and_dynamixel/`).