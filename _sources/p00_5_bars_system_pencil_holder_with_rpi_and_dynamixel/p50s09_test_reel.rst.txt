##############################
9. Test sur le robot réel
##############################

Le robot réel utilise deux moteurs Dynamixel AX-12A, pilotés par un Raspberry Pi 5.

Le script ``dxl_calibration.py`` (package ``five_bars_hardware``) permet de :

- trouver les moteurs branchés (``scan``) ;
- enregistrer leur position de référence et leur sens (``calib``) ;
- lire les angles et la position du stylo (``read``).

.. code-block:: bash


   ros2 launch five_bars_control real.launch.py calibration:=/ws/src/dynamixel_calibration.yaml drawing:=insa motor_max_speed:=0.3


.. figure:: resources/img/insa_photo_robot.jpg
   :width: 350px
   :align: center

   Le robot réel après l'écriture d'INSA.

.. figure:: resources/img/insa_photo_feuille.jpg
   :width: 350px
   :align: center

   INSA écrit par le robot (54 x 20 mm). Le stylo ne se lève pas : on voit les traits qui relient les lettres.

Limites observées
=================

Le tracé est saccadé :

- ``insa_reel`` envoie un point par millimètre toutes les 0,3 s : les moteurs
  avancent par petits mouvements au lieu d'un mouvement continu ;
- un AX-12A tourne par pas de 0,29° (1024 positions sur 300°), soit environ 0,5 mm
  au bout des bras ;
- le jeu des engrenages et des liaisons fait trembler le stylo ;
- la calibration a été faite à l'œil (bras verticaux), ce qui déforme un peu les lettres.

Le moteur droit a posé un problème plus important. Bras verticaux, les deux moteurs
sont à la position 0, au bout de leur plage. Le bras droit ne peut donc pas s'ouvrir
vers l'extérieur sans entrer dans la zone morte de l'AX-12A (60° où le moteur ne
mesure rien). Dans la posture prévue, INSA demandait justement au bras droit de
s'ouvrir vers l'extérieur : le bras droit est resté bloqué, le bras gauche a forcé,
et les moteurs se sont mis en surcharge (``Overload error``). INSA a donc été écrit
dans l'autre posture, bras droit replié vers la gauche, ce qui réduit la zone
accessible (INSA de 54 x 20 mm).

Pistes d'amélioration : refixer les bras sur les moteurs pour qu'ils soient à la
position 512 (milieu de la plage) bras verticaux, refaire une calibration plus
précise, et envoyer les points plus souvent pour un mouvement plus fluide.