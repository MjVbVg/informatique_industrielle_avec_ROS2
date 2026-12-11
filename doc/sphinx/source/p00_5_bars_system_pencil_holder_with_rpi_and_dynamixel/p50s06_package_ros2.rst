#########################################
6. Package ROS 2 de contrôle du robot
#########################################

Le package ``five_bars_control`` permet de piloter le stylo du robot.
On lui donne une position du stylo, il calcule les angles des deux moteurs
et les envoie au robot.

.. code-block:: text

   writer  --(position du stylo)-->  pen_controller  --(angles q1, q4)-->  ros2_control  -->  robot

Les noeuds :

- ``pen_controller`` : reçoit la position voulue du stylo sur ``/pen_target``,
  calcule les angles avec le modèle géométrique inverse
  (voir :ref:`mechanical_description`) et les envoie aux moteurs.
  Si le point est inatteignable, aucune commande n'est envoyée.
- ``drawer`` : fait dessiner un cercle.
- ``writer`` : fait écrire un texte à partir d'une liste de points.
- ``pen_trace`` : affiche dans RViz le trajet suivi par le stylo.

ros2_control fait le lien avec le robot : le même code fonctionne
en simulation et sur le robot réel.