#!/usr/bin/env bash
# Exécuté une seule fois, à la création du Dev Container (postCreateCommand).
set -o pipefail

# 1. Environnement ROS dans chaque terminal bash de VS Code.
#    (Les terminaux VS Code ne passent pas par /entrypoint.sh, il faut donc le faire ici.)
if ! grep -q "five_bars devcontainer" ~/.bashrc; then
  cat >> ~/.bashrc <<'EOF'

# --- five_bars devcontainer ---
source /opt/ros/${ROS_DISTRO}/setup.bash
[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash
[ -f /etc/ros2_aliases.bash ] && source /etc/ros2_aliases.bash
# Met à jour l'autocomplétion C++ après un nouveau paquet ou un nouveau fichier source.
alias fb_compile_db='bash /ws/.devcontainer/merge_compile_commands.sh'
cd /ws
EOF
fi

# 2. Cache rosdep pour cet utilisateur (les raccourcis ros2_build* appellent rosdep).
rosdep update --rosdistro "${ROS_DISTRO}" || echo "!!! rosdep update a échoué (réseau ?) : ros2_build* ne marchera pas tant qu'il n'a pas réussi."

# 3. Première compilation (build/ et install/ de l'image sont masqués par le montage de /ws).
#    --symlink-install : même mode que les raccourcis ros2_build* du cours.
#    CMAKE_EXPORT_COMPILE_COMMANDS reste dans le cache CMake : les compilations suivantes
#    (ros2_build*) continuent de produire build/<paquet>/compile_commands.json.
#    (Pas de `set -u` ici : les scripts setup.bash de ROS lisent des variables non définies.)
source "/opt/ros/${ROS_DISTRO}/setup.bash"
cd /ws
colcon build --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  || echo "!!! colcon build a échoué : relance-le dans un terminal pour voir l'erreur."

# 4. Base de compilation unique pour l'autocomplétion C++ (cf. C_Cpp.default.compileCommands).
bash /ws/.devcontainer/merge_compile_commands.sh /ws \
  || echo "!!! Fusion des compile_commands.json impossible : lance fb_compile_db après une compilation réussie."
