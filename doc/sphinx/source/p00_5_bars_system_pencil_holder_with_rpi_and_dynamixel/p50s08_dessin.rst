####################################
8. Dessiner avec le système 5 barres
####################################

Le noeud ``writer`` fait écrire « INSA » au robot.

Les lettres sont définies dans ``config/insa.yaml`` sous forme de liste de points
(x et y en mm, stylo levé ou baissé). Le robot passe d'un point à l'autre
à vitesse constante (15 mm/s).
Le vrai robot ne peut pas lever le stylo : il est posé au début du I et reste posé
ensuite. Les lettres sont donc reliées entre elles, en simulation comme en réel.

Les lettres font 15 × 25 mm et sont placées dans la zone que le robot peut atteindre
(x entre 30 et 110 mm, y entre 155 et 185 mm).

Pour lancer l'écriture, dans le conteneur Docker :

.. code-block:: bash

   source install/setup.bash
   ros2 launch five_bars_control write.launch.py

Le noeud ``drawer`` permet aussi de dessiner un cercle :

.. code-block:: bash

   ros2 launch five_bars_control draw.launch.py