##############################
10. Simulation du robot
##############################

Le robot est simulé avec MuJoCo (package ``five_bars_mujoco``), à la place de Gazebo.
MuJoCo calcule la physique du robot, y compris la chaîne fermée des 5 barres.

ros2_control est relié au simulateur par l'interface ``five_bars_hardware`` :
le code de dessin ne sait pas s'il pilote la simulation ou le robot réel.

Pour lancer la simulation seule :

.. code-block:: bash

   ros2 launch five_bars_bringup ros2_control_sim.launch.py