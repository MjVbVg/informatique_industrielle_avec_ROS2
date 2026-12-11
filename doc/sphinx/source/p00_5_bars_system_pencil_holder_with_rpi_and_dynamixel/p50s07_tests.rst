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


****************************************
Tests ajoutés : simulation et sécurité
****************************************

Quatre fichiers de tests ont été ajoutés :

.. list-table::
   :header-rows: 1
   :widths: 40 30 30

   * - Fichier
     - Ce qui est testé
     - État actuel
   * - ``five_bars_mujoco/test/test_sim_node.py``
     - le nœud ``sim_node`` (simulation MuJoCo)
     - 9 tests, tous passent
   * - ``five_bars_mujoco/test/test_state_updater.py``
     - le nœud ``state_updater`` (état complet de la chaîne fermée)
     - 8 tests, tous passent
   * - ``five_bars_control/test/test_pen_controller_collisions.py``
     - ``pen_controller`` refuse les points où les bras se heurtent
     - 3 tests, **1 échoue** (fonction pas encore codée)
   * - ``five_bars_control/test/test_pen_controller_motion_limits.py``
     - ``pen_controller`` limite vitesse et accélération des moteurs
     - 5 tests, **3 échouent** (fonction pas encore codée)

Les tests de ``five_bars_control`` ont été écrits **avant** le code (démarche TDD) :
ils décrivent ce que ``pen_controller`` doit faire. Leurs échecs actuels sont normaux,
ils disparaîtront quand la fonction sera codée.

Pour les lancer, dans le conteneur :

.. code-block:: bash

   cd /ws
   colcon build --symlink-install
   colcon test --packages-select five_bars_mujoco five_bars_control
   colcon test-result --verbose

Pour lancer un seul fichier et voir le détail de chaque test :

.. code-block:: bash

   cd /ws/src/five_bars_mujoco/test
   PYTHONPATH=$PWD:$PYTHONPATH launch_test test_sim_node.py

.. note::

   ``colcon test`` compte **un seul** résultat par fichier ``launch_test`` (par exemple
   « 7 passed » pour ``five_bars_mujoco`` : 5 tests de ``test_sim.py`` + 2 fichiers).
   Le détail test par test est dans la sortie de ``launch_test`` ou dans
   ``build/<paquet>/test_results/``.


Un test qui ne peut pas échouer ne sert à rien
==============================================

Un test qui passe ne prouve rien s'il passerait aussi avec un code faux. Pour chaque test,
on a donc **volontairement introduit une erreur** et vérifié que le test la détecte.
L'erreur est introduite dans une **copie** du code (dans ``/tmp`` du conteneur, placée en
tête du ``PYTHONPATH``) : le code du dépôt n'est jamais modifié. Cette technique s'appelle
le *test par mutation*.

Les sorties ci-dessous sont les **vrais messages** obtenus (raccourcis quand ils sont longs).
Pour ``pen_controller`` (collisions, vitesse, accélération), le code actuel suffit à faire
échouer les tests : ce sont ses échecs réels qui sont montrés.


Le juge : ``chain_geometry.py``
===============================

Pour juger un nœud, il faut une référence qui **ne réutilise pas** le code testé. Les nœuds
``sim_node`` et ``state_updater`` s'appuient sur la classe ``FiveBarsSim`` : la référence
ne peut donc pas être ``FiveBarsSim``.

``five_bars_mujoco/test/chain_geometry.py`` refait les calculs à la main, avec les longueurs
lues dans le modèle et de simples sommes de vecteurs :

* ``a3_left`` / ``a3_right`` : position du pivot A3 par la chaîne gauche (A1 → A2 → A3)
  et par la chaîne droite (A5 → A4 → A3) ;
* ``closure_gap`` : distance entre ces deux points. Une chaîne bien fermée donne 0 ;
* ``pen_xy`` : position de la pointe du stylo, portée par ``link2`` ;
* ``HOME_QPOS``, ``Q1_RANGE``, ``Q4_RANGE`` : configuration *home* et débattements des moteurs.


``test_sim_node.py`` : la simulation MuJoCo
===========================================

Le test lance ``sim_node`` sans fenêtre (``use_viewer:=false``), le remet en *home*
avant chaque test (service ``/five_bars_sim/reset``), lui envoie des commandes ``[q1, q4]``
et lit ce qu'il publie.

``test_publishes_all_states``
-----------------------------

**Vérifie** : les trois topics sont publiés (moteurs, état complet avec les 4 liaisons,
stylo dans le repère ``base``), avec autant de positions et de vitesses que de noms,
à au moins la moitié de la cadence annoncée.

**Erreur introduite** : une liaison passive oubliée dans l'état complet.

.. code-block:: diff

   -        full.name = list(ALL_JOINTS)
   +        full.name = list(ALL_JOINTS)[:3]

**Échec obtenu** :

.. code-block:: text

   AssertionError: Lists differ: ['joint_A2', 'joint_q1', 'joint_q4'] != ['joint_A2', 'joint_A4', 'joint_q1', 'joint_q4']

``test_starts_at_home``
-----------------------

**Vérifie** : après un reset, les 4 angles sont ceux de la configuration *home*
du modèle (assemblage CAO), à 1 mrad près.

**Erreur introduite** : le reset remet tout à zéro au lieu de charger la configuration *home*.

.. code-block:: diff

   -        mujoco.mj_resetDataKeyframe(self.model, self.data, self.model.key("home").id)
   +        mujoco.mj_resetData(self.model, self.data)

**Échec obtenu** :

.. code-block:: text

   AssertionError: 0.5267381437812162 != 1.570796 within 0.001 delta (1.0440578562187839 difference) : joint_q1

``test_follows_command``
------------------------

**Vérifie** : après la commande ``(q1, q4) = (2.0, 1.3)`` rad, les moteurs y arrivent en moins de 5 s.

**Erreur introduite** : q1 et q4 inversés à la réception de la commande.

.. code-block:: diff

   -        q1, q4 = self.sim.set_command(msg.data[0], msg.data[1])
   +        q1, q4 = self.sim.set_command(msg.data[1], msg.data[0])

**Échec obtenu** :

.. code-block:: text

   AssertionError: False is not true : les moteurs n'ont pas rejoint (2.0, 1.3) en 5.0 s (dernière position [1.3 2. ])

``test_full_state_closes_the_chain``
------------------------------------

**Vérifie** : pour trois commandes, les angles publiés referment la chaîne : A3 calculé par
la gauche et par la droite (``closure_gap``) sont à moins de 0,1 mm l'un de l'autre.

**Erreur introduite** : les positions de l'état complet publiées dans le mauvais ordre
(elles ne correspondent plus aux noms).

.. code-block:: diff

   -        full.position = [pos[j] for j in ALL_JOINTS]
   +        full.position = [pos[j] for j in reversed(ALL_JOINTS)]

**Échec obtenu** :

.. code-block:: text

   AssertionError: 0.3475485817749958 not less than 0.0001 : commande (1.5707963267948966, 1.1519173063162575) : A3 gauche et droit à 347.549 mm

``test_pen_position_matches_joint_angles``
------------------------------------------

**Vérifie** : la position du stylo publiée est celle calculée par ``pen_xy`` à partir des
angles publiés, à 1 µm près.

**Erreur introduite** : on publie la position du pivot A3 au lieu de la pointe du stylo
(dans ``sim.py``).

.. code-block:: diff

   -        return self.data.site_xpos[self._pen].copy()
   +        return self.data.site_xpos[self._s2].copy()

**Échec obtenu** :

.. code-block:: text

   AssertionError:
   Not equal to tolerance rtol=1e-07, atol=1e-06
   stylo publié ≠ stylo placé par la chaîne gauche
   Mismatched elements: 2 / 2 (100%)
   Max absolute difference: 0.02635876
    x: array([0.068745, 0.192063])
    y: array([0.042387, 0.193552])

``test_command_is_saturated_to_joint_limits``
---------------------------------------------

**Vérifie** : une commande hors débattements ``(10, -10)`` rad arrête les moteurs en butée,
à ``(q1 max, q4 min)``.

**Erreur introduite** : chaque moteur est saturé avec les débattements de l'autre moteur.

.. code-block:: diff

   -        a = self._act[ACTUATED_JOINTS.index(joint)]
   +        a = self._act[1 - ACTUATED_JOINTS.index(joint)]

**Échec obtenu** :

.. code-block:: text

   AssertionError:
   Not equal to tolerance rtol=1e-07, atol=0.001
   commande hors débattements non saturée
   Mismatched elements: 2 / 2 (100%)
   Max absolute difference: 0.3491
    x: array([2.618 , 0.5236])
    y: array([2.9671, 0.1745])

``test_invalid_commands_are_ignored``
-------------------------------------

**Vérifie** : les commandes mal formées (1 ou 3 valeurs, ``nan``, ``inf``) ne font pas bouger le robot.

**Erreur introduite** : la vérification de la commande est trop laxiste.

.. code-block:: diff

   -        if len(msg.data) != 2 or not all(math.isfinite(v) for v in msg.data):
   +        if len(msg.data) < 2:

**Échec obtenu** : la commande ``(1.0, 2.0, 3.0)`` a été prise pour ``(1.0, 2.0)``.

.. code-block:: text

   AssertionError:
   Not equal to tolerance rtol=1e-07, atol=0.001
   une commande invalide a fait bouger le robot
   Mismatched elements: 2 / 2 (100%)
   Max absolute difference: 1.46750053
    x: array([1.000003, 2.617995])
    y: array([1.570796, 1.150494])

``test_reset_returns_home``
---------------------------

**Vérifie** : après un déplacement, le service ``reset`` ramène le robot en *home*.

**Erreur introduite** : le service répond « succès » sans rien faire.

.. code-block:: diff

   -        self._lock_and(self.sim.reset)
   +        pass

**Échec obtenu** :

.. code-block:: text

   AssertionError: 2.0000000000000098 != 1.570796 within 0.001 delta (0.4292040000000097 difference) : joint_q1

``test_motor_speed_is_limited``
-------------------------------

**Vérifie** : lors d'un grand saut de commande, la vitesse des moteurs ne dépasse pas
6 rad/s (vitesse des servos AX-12A), avec 10 % de marge, et le robot bouge réellement.

**Erreur introduite** : limitation de vitesse désactivée.

.. code-block:: diff

   -        self.sim = FiveBarsSim(p("model_path") or None, max_speed=max_speed if max_speed > 0 else None)
   +        self.sim = FiveBarsSim(p("model_path") or None, max_speed=None)

**Échec obtenu** :

.. code-block:: text

   AssertionError: 12.9927639476449 not less than or equal to 6.6000000000000005 : vitesse moteur 12.99 rad/s > 6.0 rad/s


``test_state_updater.py`` : état complet de la chaîne fermée
============================================================

Seuls q1 et q4 sont mesurés (moteurs). ``state_updater`` calcule les angles et vitesses des
pivots passifs ``joint_A2`` et ``joint_A4``, puis publie l'état complet sur ``/joint_states``.
C'est ce dont ``robot_state_publisher`` a besoin pour afficher le robot, simulé ou réel, dans RViz.

Le test publie de faux états moteurs sur ``/joint_state_broadcaster/joint_states``, comme le
ferait ``ros2_control``, pour 5 configurations (dont *home*), et lit la sortie.

``test_output_contains_all_joints``
-----------------------------------

**Vérifie** : la sortie contient les 4 liaisons, avec 4 positions et 4 vitesses.

**Erreur introduite** : seuls les moteurs sont recopiés dans la sortie.

.. code-block:: diff

            pos = self.model.joint_positions()
   +        ALL_JOINTS = ("joint_q1", "joint_q4")

**Échec obtenu** :

.. code-block:: text

   AssertionError: Lists differ: ['joint_q1', 'joint_q4'] != ['joint_A2', 'joint_A4', 'joint_q1', 'joint_q4']

``test_passive_joints_close_the_chain``
---------------------------------------

**Vérifie** : pour chaque configuration, les angles publiés referment la chaîne à
10\ :sup:`-8` m près (``closure_gap``).

**Erreur introduite** : tolérance de la résolution trop large (paramètre ``tolerance``).

.. code-block:: diff

   -        self.declare_parameter("tolerance", 1e-9)
   +        self.declare_parameter("tolerance", 1e-3)

**Échec obtenu** :

.. code-block:: text

   AssertionError: 9.289131236974003e-05 not less than 1e-08 : (1.570796, 1.150494) : A3 gauche et droit à 0.092891 mm

``test_home_passive_joints_match_cad_assembly``
-----------------------------------------------

**Vérifie** : en *home*, les angles passifs calculés sont ceux de l'assemblage CAO,
à 1 mrad près. Deux solutions referment la chaîne (« coude » d'un côté ou de l'autre), et
un même angle peut s'écrire à 2π près : ce test vérifie qu'on publie **la bonne**.

**Erreur introduite** : le point de départ de la résolution est faussé (angles passifs
initiaux changés de signe).

.. code-block:: diff

   +        for _j in ('joint_A2', 'joint_A4'):
   +            self.model.data.qpos[self.model._qadr[_j]] *= -1.0
   +        self.model.solve_closure()
            self._last_good = self.model.data.qpos.copy()

**Échec obtenu** : la chaîne est bien fermée (le test précédent passe), mais l'angle publié
a fait deux tours de trop (−0,689 − 4π = −13,255).

.. code-block:: text

   AssertionError: -13.255461559183153 != -0.68923 within 0.001 delta (12.566231559183153 difference) : joint_A2

``test_pen_position_matches_joint_angles``
------------------------------------------

**Vérifie** : le stylo publié sur ``/five_bars/pen_position`` est celui calculé par ``pen_xy``
à partir des angles publiés (à 1 nm près), dans le repère ``base``.

**Erreur introduite** : même erreur que pour ``sim_node``, position du pivot A3 au lieu du stylo.

.. code-block:: diff

   -        return self.data.site_xpos[self._pen].copy()
   +        return self.data.site_xpos[self._s2].copy()

**Échec obtenu** :

.. code-block:: text

   AssertionError:
   Not equal to tolerance rtol=1e-07, atol=1e-09
   (1.570796, 1.150494) : stylo publié ≠ chaîne gauche
   Mismatched elements: 2 / 2 (100%)
   Max absolute difference: 0.02638168
    x: array([0.099826, 0.201176])
    y: array([0.073445, 0.20218 ])

``test_passive_velocities_match_finite_differences``
----------------------------------------------------

**Vérifie** : les vitesses passives publiées correspondent à la dérivée numérique des
angles passifs (deux configurations séparées de h = 10\ :sup:`-4` rad).
Les vitesses moteurs sont recopiées telles quelles.

**Erreur introduite** : vitesses passives mises à zéro.

.. code-block:: diff

   -        vel = {"joint_q1": dq1, "joint_A2": dqa2, "joint_q4": dq4, "joint_A4": dqa4}
   +        vel = {"joint_q1": dq1, "joint_A2": 0.0, "joint_q4": dq4, "joint_A4": 0.0}

**Échec obtenu** :

.. code-block:: text

   AssertionError: 0.0 != -1.1022823027051487 within 0.0011022823027051487 delta (1.1022823027051487 difference) : joint_A2 : vitesse publiée 0.00000 rad/s, différence finie -1.10228 rad/s

``test_unreachable_input_publishes_nothing``
--------------------------------------------

**Vérifie** : pour des angles impossibles (q1 = 30°, q4 = 150°, bras croisés), rien n'est
publié, puis le nœud répond à nouveau normalement.

**Erreur introduite** : le ``return`` après l'échec de la résolution est oublié.

.. code-block:: diff

                    "(hors espace de travail ?)", throttle_duration_sec=1.0)
   -            return

**Échec obtenu** : le nœud publie l'ancien état comme s'il était valide.

.. code-block:: text

   AssertionError: Lists differ: [sensor_msgs.msg.JointState(header=std_msg[94783 chars]=[])] != []
   First list contains 309 additional elements.
   ... : un état complet a été publié pour une chaîne impossible

``test_input_without_motor_joints_is_ignored``
----------------------------------------------

**Vérifie** : un message qui ne contient ni ``joint_q1`` ni ``joint_q4`` est ignoré.

**Erreur introduite** : les angles sont lus par position dans le message, sans regarder les noms.

.. code-block:: diff

   -        if "joint_q1" not in idx or "joint_q4" not in idx:
   -            return
   -        q1, q4 = msg.position[idx["joint_q1"]], msg.position[idx["joint_q4"]]
   +        idx = {"joint_q1": 0, "joint_q4": 1}
   +        q1, q4 = msg.position[0], msg.position[1]

**Échec obtenu** :

.. code-block:: text

   AssertionError: Lists differ: [sensor_msgs.msg.JointState(header=std_msg[1049376 chars]=[])] != []
   First list contains 3523 additional elements.
   ... : un état a été publié sans joint_q1 ni joint_q4 en entrée

``test_input_stamp_is_kept``
----------------------------

**Vérifie** : la sortie garde l'horodatage du message d'entrée (indispensable pour que
les TF correspondent à l'instant de la mesure).

**Erreur introduite** : la sortie est toujours horodatée à l'heure courante.

.. code-block:: diff

   -        out.header.stamp = msg.header.stamp if msg.header.stamp.sec or msg.header.stamp.nanosec \
   -            else self.get_clock().now().to_msg()
   +        out.header.stamp = self.get_clock().now().to_msg()

**Échec obtenu** :

.. code-block:: text

   AssertionError: Tuples differ: (1797000931, 702214166) != (1234, 5678)


``test_pen_controller_collisions.py`` : refuser les points en collision
=======================================================================

Le modèle inverse peut trouver des angles (q1, q4) dans les débattements pour un point
où, en réalité, les bras se heurtent. ``pen_controller`` ne doit envoyer **aucune commande**
pour un tel point.

**Juge : MuJoCo.** Le modèle ``five_bars.xml`` n'a pas de collisions (``contype = conaffinity = 0``).
Le test les active, en mémoire seulement, sur ``link1`` à ``link4`` **avant la compilation**
(MuJoCo ne calcule l'enveloppe convexe d'une pièce que si elle peut entrer en collision).
``link2`` et ``link3`` sont exclus l'un de l'autre, car articulés ensemble en A3.
Le test balaie une grille de points (pas de 4 mm), garde ceux que le modèle inverse atteint
dans les débattements, place le robot MuJoCo dans chaque configuration et demande à MuJoCo
s'il y a contact entre deux bras.

.. note::

   MuJoCo approche chaque pièce par son enveloppe convexe : la zone de collision trouvée est
   un peu plus large que la réalité. Le bâti et les butées ne sont pas pris en compte.

``test_survey_finds_colliding_points``
--------------------------------------

**Vérifie** : le juge trouve au moins un point en collision. Sinon, le test suivant
passerait sans rien vérifier (c'est un test du test).

**Erreur introduite** (dans le juge) : collisions non activées avant la compilation.

.. code-block:: diff

            for geom in spec.body(body).geoms:
   -            geom.contype = 1
   -            geom.conaffinity = 1
   +            pass

**Échec obtenu** :

.. code-block:: text

   AssertionError: 0 not greater than 0 : aucun point atteignable en collision trouvé : la géométrie a-t-elle changé ?

``test_free_point_is_accepted``
-------------------------------

**Vérifie** (témoin) : pour le point libre le plus proche de *home*, ``pen_controller``
envoie bien une commande. Un ``pen_controller`` qui refuserait tout passerait sinon le test suivant.

**Erreur introduite** : ``pen_controller`` reçoit des débattements impossibles et refuse donc tout.

.. code-block:: diff

   -        "limits.q1_max": ORACLE.q1_range[1],
   +        "limits.q1_max": ORACLE.q1_range[0] - 0.1,

**Échec obtenu** :

.. code-block:: text

   AssertionError: [] is not true : aucune commande pour le point libre (0.072, 0.204) m

``test_colliding_points_send_no_command``
-----------------------------------------

**Vérifie** : pour chaque point en collision trouvé par le juge, aucune commande n'est envoyée.

**Échec actuel** (code de ``pen_controller`` non modifié : il ne vérifie que les débattements) :
les 156 points en collision sont acceptés.

.. code-block:: text

   AssertionError: Lists differ: ['  (0.016, -0.076) m -> q1=51.3°, q4=149.[13707 chars]nk4'] != []
   First list contains 156 additional elements.
   ... : pen_controller a envoyé une commande pour 156 point(s) en collision sur 156 :
     (0.016, -0.076) m -> q1=51.3°, q4=149.0°, contact link1-link3, link2-link4
     ...
     (0.188, -0.020) m -> q1=37.8°, q4=143.0°, contact link1-link3, link1-link4, link2-link4

Le message indique, pour chaque point, les angles et les bras qui se touchent :
c'est la liste des configurations à interdire.


``test_pen_controller_motion_limits.py`` : limiter vitesse et accélération
==========================================================================

Quand la cible du stylo saute loin, ``pen_controller`` ne doit pas envoyer d'un coup les
angles de la nouvelle cible : il doit lisser le mouvement. **Limiter n'est pas refuser** :
la cible doit quand même être atteinte.

Contrat vérifié, à travers les paramètres ROS donnés à ``pen_controller`` par le test :

.. list-table::
   :header-rows: 1
   :widths: 35 15 50

   * - Paramètre
     - Valeur
     - Règle
   * - ``command_rate_hz``
     - 100 Hz
     - commandes publiées à la période T = 10 ms pendant le trajet
   * - ``limits.max_velocity``
     - 6 rad/s
     - entre deux commandes, un moteur bouge d'au plus 6 × T = 0,06 rad
   * - ``limits.max_acceleration``
     - 30 rad/s²
     - le pas d'un moteur change d'au plus 30 × T² = 0,003 rad d'une commande à la suivante,
       départ et arrêt compris

Le test vérifie la **suite des commandes** et non l'heure d'arrivée des messages :
il est ainsi déterministe. Le scénario va de A (*home*, (0,073 ; 0,202) m)
à B ((−0,030 ; 0,170) m), soit environ 1 rad sur chaque moteur.

.. note::

   6 rad/s est la vitesse des servos dans la simulation et dans l'URDF. Pour 30 rad/s²
   (vitesse maximale atteinte en 0,2 s), il n'y a pas de donnée constructeur : c'est une
   valeur prudente, à mesurer sur le vrai robot.

``test_scenario_is_meaningful``
-------------------------------

**Vérifie** : A et B sont atteignables et dans les débattements, et chaque moteur doit tourner
d'au moins 0,5 rad. Avec un petit trajet, les tests de vitesse passeraient sans rien prouver.

**Erreur introduite** (dans le scénario) : B placé juste à côté de A.

.. code-block:: diff

   -POINT_B = (-0.030, 0.170)
   +POINT_B = (0.070, 0.200)

**Échec obtenu** :

.. code-block:: text

   AssertionError: 0.012279063386607225 not greater than 0.5 : A et B trop proches : chaque moteur doit tourner d'au moins 0.5 rad

``test_far_target_is_reached``
------------------------------

**Vérifie** : en moins de 5 s, la dernière commande envoyée correspond aux angles de B.

**Erreur introduite** : débattement de q1 limité à 2,0 rad. A (q1 = 1,57 rad) reste
autorisé, B (q1 = 2,70 rad) ne l'est plus.

.. code-block:: diff

   -        "limits.q1_max": Q1_RANGE[1],
   +        "limits.q1_max": 2.0,

**Échec obtenu** :

.. code-block:: text

   AssertionError: False is not true : aucune commande n'a amené le robot en B (2.703822764608649, 2.175079652204772) en 5 s

``test_velocity_is_limited``
----------------------------

**Vérifie** : pendant le trajet A → B, aucun moteur ne bouge de plus de 0,06 rad entre
deux commandes.

**Échec actuel** (code non modifié) : ``pen_controller`` envoie directement les angles de B.

.. code-block:: text

   AssertionError: q1 bouge de +1.1335 rad entre deux commandes (n° 0), soit 113.4 rad/s à 100 Hz > 6.0 rad/s (borne 0.0600 rad par pas)

``test_acceleration_is_limited_on_start_and_stop``
--------------------------------------------------

**Vérifie** : le robot part du repos et s'arrête sur B sans à-coup : le pas de chaque moteur
change d'au plus 0,003 rad d'une commande à la suivante.

**Échec actuel** (code non modifié) :

.. code-block:: text

   AssertionError: départ et arrêt A -> B : le pas de q1 change de +1.1335 rad entre deux commandes (n° 0), soit 11335 rad/s² à 100 Hz > 30 rad/s² (borne 0.0030 rad par pas)

``test_acceleration_is_limited_on_direction_change``
----------------------------------------------------

**Vérifie** : on part vers B, puis la cible revient en A au bout de 0,15 s. Le demi-tour doit
aussi respecter l'accélération maximale (freiner avant de repartir).

**Échec actuel** (code non modifié) :

.. code-block:: text

   AssertionError: demi-tour A -> B -> A : le pas de q1 change de +1.1335 rad entre deux commandes (n° 0), soit 11335 rad/s² à 100 Hz > 30 rad/s² (borne 0.0030 rad par pas)


***************
Tests de style
***************

Les tests précédents vérifient que le code **fonctionne**. Les tests de style ne lancent pas
le code : ils **lisent les fichiers source** et signalent ce qui ne respecte pas les conventions
de ROS 2 (présentation, imports, docstrings…) ou ressemble à un bug (cppcheck).

Ils sont fournis par ROS 2 (paquets ``ament_lint``) et activés dans **tous les paquets** du projet :

* paquets C++/CMake : ``ament_lint_auto`` dans ``CMakeLists.txt`` (bloc ``if(BUILD_TESTING)``)
  et ``package.xml`` (``<test_depend>ament_lint_auto</test_depend>``,
  ``<test_depend>ament_lint_common</test_depend>``) ;
* paquet Python ``five_bars_mujoco`` : fichiers ``test/test_flake8.py`` et ``test/test_pep257.py``.

.. list-table::
   :header-rows: 1
   :widths: 18 52 30

   * - Outil
     - Ce qu'il vérifie
     - État actuel
   * - ``flake8``
     - Python : longueur des lignes (99 caractères), ordre des imports, imports ou variables
       inutilisés, espaces, docstrings
     - échoue dans les 6 paquets (code du projet)
   * - ``pep257``
     - Python : format des docstrings
     - échoue dans ``five_bars_mujoco`` (2 erreurs)
   * - ``cpplint``
     - C++ : règles de style de Google (lignes, espaces, ``namespace``, gardes d'en-tête)
     - échoue dans les 3 paquets C++
   * - ``cppcheck``
     - C++ : bugs probables (dépassement de tableau, variable non initialisée, fuite mémoire…)
     - **passe** : aucun bug détecté
   * - ``xmllint``
     - ``package.xml`` et fichiers XML conformes à leur schéma
     - **passe**
   * - ``lint_cmake``
     - style des ``CMakeLists.txt`` et fichiers ``.cmake``
     - échoue dans ``five_bars_kinematics`` (``cmake/FindMuJoCo.cmake``)

Les fichiers de test ajoutés au projet passent tous les tests de style. Les échecs restants
sont dans le code existant : ils ne changent rien au fonctionnement du robot, il suffit de
corriger la présentation des fichiers concernés.

Pour les lancer seuls, dans le conteneur :

.. code-block:: bash

   cd /ws
   colcon build --symlink-install
   colcon test --ctest-args -L linter --pytest-args -m linter
   colcon test-result --verbose

ou un outil sur un fichier, pour voir directement les erreurs :

.. code-block:: bash

   cd /ws/src
   ament_flake8 --config /ws/ament_flake8.ini five_bars_control/launch/draw.launch.py
   ament_cpplint --filters=-legal/copyright five_bars_control/src/writer.cpp


Règles adaptées au projet
=========================

Certaines règles de ROS 2 sont de pures **conventions de présentation** que le projet a fait
d'autres choix. Elles sont désactivées, pour que les tests signalent les vrais écarts au lieu
de les noyer (plus de 1 200 erreurs avant réglage, presque toutes dues aux guillemets) :

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Règle désactivée
     - Raison
   * - flake8 ``Q000`` (guillemets)
     - ROS 2 impose ``'...'`` ; le projet écrit ``"..."`` partout. Configuration commune dans
       ``five_bars_ws/ament_flake8.ini`` (celle de ROS 2 + ``Q000``).
   * - pep257 ``D213``
     - ROS 2 veut le résumé d'une docstring sur la deuxième ligne ; le projet le met sur la
       première (le plus courant en Python).
   * - ``copyright`` (et ``legal/copyright`` de cpplint)
     - vérifie un en-tête de licence en haut de chaque fichier : aucun fichier n'en a.
   * - ``uncrustify``
     - reformate tout le C++ selon un modèle strict ; redondant avec cpplint.

À l'inverse, ``cppcheck`` est **activé** alors que ROS 2 le désactive par défaut pour les
versions 2.x (trop lentes sur les gros projets) : le projet est petit, et c'est l'outil qui
trouve de vrais bugs.


Exemples d'échecs
=================

``flake8``
----------

**Échec actuel** (``five_bars_control/launch/draw.launch.py``) :

.. code-block:: text

   five_bars_control/launch/draw.launch.py:13:1: I100 Import statements are in the wrong order. 'from ament_index_python.packages import get_package_share_directory' should be before 'import yaml'
   five_bars_control/launch/draw.launch.py:24:100: E501 line too long (104 > 99 characters)

``I100`` : les imports doivent être rangés (bibliothèque standard, puis les autres, par ordre
alphabétique). ``E501`` : ligne de plus de 99 caractères.

``pep257``
----------

**Échec actuel** (``five_bars_mujoco/five_bars_mujoco/sim.py``) :

.. code-block:: text

   ./five_bars_mujoco/sim.py:178 in public method `settle`: D401: First line should be in imperative mood (perhaps 'Simulate', not 'Simulation')

La première ligne d'une docstring doit être un verbe à l'impératif (« Simule… »), pas un nom.

``cpplint``
-----------

**Échec actuel** (``five_bars_control/src/writer.cpp`` et ``five_bars_kinematics/src/kinematics.cpp``) :

.. code-block:: text

   /ws/src/five_bars_control/src/writer.cpp:117:  Could not find a newline character at the end of the file.  [whitespace/ending_newline] [5]
   /ws/src/five_bars_kinematics/src/kinematics.cpp:120:  Namespace should be terminated with "// namespace five_bars_kinematics"  [readability/namespace] [5]

``cppcheck``
------------

Passe sur le code actuel. **Erreur introduite** dans une copie de ``pen_controller.cpp`` :
lecture en dehors d'un tableau de 2 éléments (les indices valides sont 0 et 1).

.. code-block:: diff

   +    double angles[2] = {q->q1, q->q4};
        std_msgs::msg::Float64MultiArray cmd;
   -    cmd.data = {q->q1, q->q4};
   +    cmd.data = {angles[1], angles[2]};

**Échec obtenu** : le bug est trouvé sans même compiler ni lancer le nœud.

.. code-block:: text

   [/tmp/lintmut/src/pen_controller.cpp:77]: (error: arrayIndexOutOfBounds) Array 'angles[2]' accessed at index 2, which is out of bounds.

``xmllint``
-----------

Passe sur le code actuel. **Erreur introduite** dans une copie du ``package.xml`` de
``five_bars_control`` : une dépendance ajoutée **après** la balise ``<export>``, au lieu d'avant.

**Échec obtenu** :

.. code-block:: text

   /tmp/lintmut/xml/package.xml:41: element test_depend: Schemas validity error : Element 'test_depend': This element is not expected.
   /tmp/lintmut/xml/package.xml fails to validate

``lint_cmake``
--------------

**Échec actuel** (``five_bars_kinematics/cmake/FindMuJoCo.cmake``) :

.. code-block:: text

   cmake/FindMuJoCo.cmake:0: Find modules should use uppercase names; consider using FindMUJOCO.cmake [convention/filename]
   cmake/FindMuJoCo.cmake:37: Weird indentation; use 2 spaces [whitespace/indent]
   cmake/FindMuJoCo.cmake:56: Weird variable passed to std args, should be MUJOCO not MuJoCo [package/stdargs]


******************************
Tests de la documentation
******************************

La documentation du projet (les pages de cette partie) a aussi ses tests, dans
``doc/sphinx/tests/``. Ils ne demandent pas ROS : ils relisent les pages et le dépôt.

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Fichier
     - Ce qui est vérifié
   * - ``test_build.py``
     - les pages du projet compilent sans aucun avertissement Sphinx (titres, liens,
       table des matières)
   * - ``test_doc_matches_code.py``
     - la doc dit vrai sur le code : commandes ``ros2 launch`` et ``ros2 run``, fichiers, topics,
       nœuds et noms de tests cités existent ; les nombres de tests annoncés sont justes ; la
       vitesse, la taille des lettres et la zone d'écriture correspondent à ``insa.yaml``
   * - ``test_spelling.py``
     - orthographe, avec le dictionnaire français (le code et les ``littéraux`` sont ignorés)

Pour les lancer :

.. code-block:: bash

   sudo apt install hunspell-fr
   cd doc/sphinx
   pip install -r requirements.txt -r tests/requirements.txt
   pytest tests

Le correcteur ne connaît pas les termes techniques. Quand il signale un mot juste (nom de
logiciel, anglicisme du métier…), on l'ajoute, une ligne par mot, dans
``doc/sphinx/tests/spelling/mots_du_projet.txt``. Le code et les noms écrits comme du code
(entre doubles accents graves) ne sont jamais vérifiés.
