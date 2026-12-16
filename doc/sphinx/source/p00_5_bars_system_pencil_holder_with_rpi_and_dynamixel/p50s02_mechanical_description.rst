
.. _mechanical_description:

########################################################
Description mécanique de la plateforme système 5 barres
########################################################

.. géométrie du système 5 barres
.. cinématique du système 5 barres
.. dynamique du système 5 barres


.. figure:: resources/img/schema_cinematique.svg
   :align: center

Comment le Modèle Géométrique Direct (MGD) a été établi ??
----------------------------

Pour trouver le Modèle Géométrique Direct (MGD) du mécanisme à 5 barres, on part des angles articulaires des actionneurs (et des longueurs l0 = 137,98 mm, l1 = 80 mm, l2 = 157 mm, l3 = 147 mm et l4 = 79 mm) pour remonter pas à pas jusqu'à la position (xP, yP) du support de stylo P dans le repère fixe (x0, y0).

1. Position des articulations intermédiaires A2 et A4 : à partir de A1(0, 0) et de l'angle q1, on calcule la position de A2 ; à partir de A5(l0, 0) et de l'angle q4, on calcule la position de A4.

2. Fermeture de la boucle cinématique en A3 : les barres A2A3 (longueur l2) et A3A4 (longueur l3) se rejoignent en A3. On détermine l'intersection des cercles de centre A2 (rayon l2) et de centre A4 (rayon l3), puis on retient la solution correspondant à la configuration réelle du montage (coude vers le haut), ce qui donne également l'orientation q2 de la barre A2A3.

3. Prise en compte du décalage du stylo P : le support de stylo étant solidaire de la barre A2A3 avec les décalages locaux dx = -16 mm et dy = 21 mm, on utilise la distance effective L = racine carrée de ((l2 + dx)² + dy²) et l'angle interne beta = atan2(dy, l2 + dx) avec l'orientation q2 pour obtenir les coordonnées (xP, yP) du stylo.

4. Contrôle de faisabilité : on vérifie que la distance entre A2 et A4 reste compatible avec les longueurs l2 et l3 afin que la boucle cinématique soit fermée.

Démarche d'obtention du Modèle Géométrique Inverse (MGI) :
----------------------------------------------------

Pour établir le Modèle Géométrique Inverse (MGI) du mécanisme à 5 barres articulées en A1(0, 0) et A5(l0, 0) (avec l0 = 137,98 mm, l1 = 80 mm, l2 = 157 mm, l3 = 147 mm et l4 = 79 mm), nous avons décomposé la géométrie en chaînes cinématiques et résolu les équations de fermeture analytiquement à l'aide de la méthode de la tangente de l'arc moitié.

Prise en compte du décalage du stylo : Le support de stylo P étant solidaire de la barre A2A3 (avec les décalages locaux dx = -16 mm et dy = 21 mm), nous avons modélisé le triangle rigide (A2, A3, P) qui tourne avec la barre l2. On en déduit la distance effective L = racine carrée de ((l2 + dx)² + dy²) et l'angle interne beta = atan2(dy, l2 + dx) pour relier la position cible (xP, yP) aux articulations voisines.

Résolution sur la chaîne gauche : À partir de l'articulation active A1 et de la position du stylo P, l'équation de fermeture géométrique est mise sous forme trigonométrique, puis résolue par substitution de tangente de l'arc moitié (t = tan(q1 / 2)), ce qui fournit deux racines candidates q1,+ et q1,-. Pour chaque branche, on calcule la position de A2 et l'orientation de la barre.

Voici le code utilisé pour notre Modèle Géométrique Inverse (MGI) : 

.. code-block:: matlab

   function [solutions, q_schema, valide] = MGI_pantographe_2(xP, yP, l0, l1, l2, l3, l4, dx, dy)
   % MGI_PANTOGRAPHE Calcule le MGI exact du pantographe 5 barres avec décalage tournant du stylo.
   %
   % Entrées :
   %   xP, yP : Coordonnées cibles de la pointe du stylo P dans R0 (en mm)
   %   l0..l4 : Longueurs des barres (en mm)
   %   dx, dy : Décalage du stylo dans le repère de la barre A2->A3 (dx = -16 mm, dy = 21 mm)
   %
   % Sorties :
   %   solutions : Matrice 4x2 des couples [q1, q4] normalisés dans [-pi, pi] (en rad)
   %   q_schema  : Couple nominal [q1, q4] correspondant au montage du schéma
   %   valide    : Booléen indiquant si au moins une configuration est atteignable

       if nargin < 3
           l0 = 137.98;
           l1 = 80;
           l2 = 157;
           l3 = 147;
           l4 = 79;
       end
       if nargin < 8
           dx = -16;
           dy = 21;
       end

       % 1. Géométrie fixe du triangle rigide (A2, A3, P)
       L = hypot(l2 + dx, dy);       % Distance fixe A2 -> P (~142.55 mm)
       beta = atan2(dy, l2 + dx);    % Angle de A2->P par rapport à A2->A3

       % 2. Chaîne gauche (A1 -> A2 -> P) : calcul de q1
       A1 = 2 * l1 * xP;
       B1 = 2 * l1 * yP;
       C1 = xP^2 + yP^2 + l1^2 - L^2;
       delta1 = A1^2 + B1^2 - C1^2;

       if delta1 < 0
           warning('Point P(%.2f, %.2f) hors de portée de la chaîne gauche.', xP, yP);
           solutions = NaN(4, 2);
           q_schema  = [NaN, NaN];
           valide    = false;
           return;
       end

       q1_vals = [
           atan2(sin(2 * atan2(B1 + sqrt(delta1), C1 + A1)), cos(2 * atan2(B1 + sqrt(delta1), C1 + A1))); % q1_plus
           atan2(sin(2 * atan2(B1 - sqrt(delta1), C1 + A1)), cos(2 * atan2(B1 - sqrt(delta1), C1 + A1)))  % q1_moins
       ];

       solutions = NaN(4, 2);

       % 3. Pour chaque solution q1 (plus et moins), on déduit A2, A3, puis q4
       for k = 1:2
           q1 = q1_vals(k);

           % Position de A2
           x2 = l1 * cos(q1);
           y2 = l1 * sin(q1);

           % Direction A2->P tournée de -beta = direction A2->A3 (angle q2)
           angle_A2P = atan2(yP - y2, xP - x2);
           q2 = angle_A2P - beta;

           % Position réelle de l'articulation A3
           x3 = x2 + l2 * cos(q2);
           y3 = y2 + l2 * sin(q2);

           % Chaîne droite (A5 -> A4 -> A3) : calcul de q4
           A2 = 2 * l4 * (x3 - l0);
           B2 = 2 * l4 * y3;
           C2 = (x3 - l0)^2 + y3^2 + l4^2 - l3^2;
           delta2 = A2^2 + B2^2 - C2^2;

           if delta2 >= 0
               q4_plus  = 2 * atan2(B2 + sqrt(delta2), C2 + A2);
               q4_moins = 2 * atan2(B2 - sqrt(delta2), C2 + A2);

               % Normalisation entre -pi et pi (-180° et 180°)
               q4_plus  = atan2(sin(q4_plus),  cos(q4_plus));
               q4_moins = atan2(sin(q4_moins), cos(q4_moins));

               % Stockage : pour k=1 (q1+), ligne 1 = (q1+, q4-) [schéma], ligne 2 = (q1+, q4+)
               %            pour k=2 (q1-), ligne 3 = (q1-, q4-), ligne 4 = (q1-, q4+)
               idx = 2*(k - 1) + 1;
               solutions(idx, :)     = [q1, q4_moins];
               solutions(idx + 1, :) = [q1, q4_plus];
           end
       end

       q_schema = solutions(1, :);
       valide   = any(~isnan(solutions(:, 1)));
   end


Afin de choisir la bonne configuration pour notre système 5 barres, nous avons choisi des coordonnées cibles pour la pointe de notre stylo et nous les avons rentrées dans le MGI afin d'obtenir les quatre configurations possibles avec un affichage graphique. Cela nous a donc permis de prendre l'option où l'on a q1+ et q4-. En voici la représentation : 

.. figure:: resources/img/config_MGI.png
   :align: center

Afin de confirmer que notre Modèle Géométrique Direct est bon et correspond bien à notre système 5 barres, nous avons rentré les valeurs de q1 et q4 pour qu'il nous calcule la position du stylo, afin de la comparer avec les coordonnées initiales rentrées dans le MGI, et nous obtenons ceci :

.. figure:: resources/img/verif_MGD.png
   :align: center

Les coordonnées imposées au départ étaient de 70mm et 180 mm ; nous pouvons donc valider notre modèle du mécanisme à 5 barres grâce à cette vérification entre le MGD et le MGI.