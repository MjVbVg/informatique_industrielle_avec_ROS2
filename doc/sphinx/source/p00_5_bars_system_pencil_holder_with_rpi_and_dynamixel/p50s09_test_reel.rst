##############################
9. Test sur le robot réel
##############################

Le robot réel utilise deux moteurs Dynamixel AX-12A, pilotés par un Raspberry Pi 5.

Le script ``dxl_calibration.py`` (package ``five_bars_hardware``) permet de :

- trouver les moteurs branchés (``scan``) ;
- enregistrer leur position de référence et leur sens (``calib``) ;
- lire les angles et la position du stylo (``read``).

.. code-block:: bash

   ros2 run five_bars_hardware dxl_calibration.py scan

Pendant la calibration, les moteurs restent relâchés pour pouvoir bouger le bras à la main.

.. A compléter avec les résultats du test réel.