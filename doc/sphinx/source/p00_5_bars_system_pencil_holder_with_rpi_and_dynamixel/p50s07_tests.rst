##########
7. Tests
##########

Le test ``five_bars_control/test/test_pen_controller.py`` vérifie une règle de sécurité :
si on demande au robot d'aller à un point inatteignable (à 10 m),
aucune commande n'est envoyée aux moteurs.

Le test lance ``pen_controller``, lui envoie ce point pendant 2 secondes,
et vérifie qu'aucun message n'arrive sur ``/forward_position_controller/commands``.

Pour lancer le test, dans le conteneur Docker :

.. code-block:: bash

   cd /ws
   colcon build
   colcon test --packages-select five_bars_control
   colcon test-result --verbose

Le package ``five_bars_kinematics`` contient aussi 22 tests qui comparent
nos modèles géométriques à la simulation MuJoCo. Ils passent tous.