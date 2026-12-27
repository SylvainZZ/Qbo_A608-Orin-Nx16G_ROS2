> **Document historique — non requalifié durant l'audit Bringup (26/12/2026).** Cette procédure cible JetPack 6.2, alors que la plateforme de référence est JetPack 6.1. Le profil VISION qualifié emploie la caméra USB `/dev/cam_usb`, non la D435. Ne pas appliquer cette procédure à la plateforme actuelle sans audit dédié.

## Référence Git actuelle — consolidation du 27 décembre 2026

Le dépôt Qbo référence maintenant explicitement le sous-module `realsense-ros`
via [`.gitmodules`](../.gitmodules), URL amont
`https://github.com/realsenseai/realsense-ros.git`, sans changer le commit épinglé :
`d7b549d324f31906cfc7da29d0db88ec32487f16` (4.56.3).

Sur le robot existant, le lancement `realsense2_camera/launch/rs_launch.py`
comporte une modification locale. Conserver cette modification et le fichier
`~/qbo_realsense_4.56.3_local.patch`, dont la présence doit être vérifiée.
Le gitlink fixe uniquement la version amont, pas le contenu modifié localement.
Le [patch Qbo versionné](../qbo_vision/tools/realsense/0001-camera-d435-defaults.patch)
reproduit les deux modifications fournies par l'opérateur (valeurs par défaut
`camera_name` et `camera_namespace` : `camera_d435`). Il a été testé hors robot
contre la source au commit épinglé : application, empreinte du blob résultant
`5a482c08`, puis application inverse réussies. Le patch local reste conservé.

Vérifier sur Qbo, sans appliquer de changement :

```bash
git -C ~/qbo_ws/src/realsense-ros apply --reverse --check \
  "$HOME/qbo_ws/src/qbo_vision/tools/realsense/0001-camera-d435-defaults.patch"
```

Le code de la caméra n'est pas recopié dans le dépôt Qbo ; ce patch ne change
ni la configuration matérielle ni le profil VISION nominal.
Ne pas lancer `git submodule update`, `git restore`, `git submodule deinit`
ou `git submodule absorbgitdirs` sur ce robot pour régulariser son état.
La déclaration peut être initialisée dans la configuration Git par
`git submodule init -- realsense-ros` sans modifier le checkout ; la branche
locale et le patch doivent rester en place.

Sur un **nouveau checkout sans travail local**, uniquement si RealSense est
nécessaire, `git submodule update --init -- realsense-ros` récupère le commit
épinglé. Sur ce nouveau checkout propre au commit épinglé, si les valeurs
Qbo sont nécessaires, vérifier puis appliquer le patch versionné :

```bash
cd ~/qbo_ws/src/realsense-ros
git apply --check ../qbo_vision/tools/realsense/0001-camera-d435-defaults.patch
git apply ../qbo_vision/tools/realsense/0001-camera-d435-defaults.patch
```

Ne pas réappliquer ce patch sur Qbo déjà corrigé. Les prérequis JetPack 6.1
restent à prendre en compte ; l'installation complète n'est pas requalifiée.

**Attention :** la procédure historique ci-dessous contient des commandes
APT, de compilation et de suppression des répertoires Colcon. Ne pas les
exécuter sur Qbo en exploitation. Aucun rebuild ni redémarrage n'est requis
pour la seule régularisation des métadonnées Git.


# ✅ D435 Setup — Installing `librealsense` and `realsense2_camera` for ROS 2 Humble on JetPack 6.2

This guide explains how to install the RealSense SDK (`librealsense`) and the ROS 2 wrapper (`realsense2_camera`) to use the Intel RealSense D435 camera on an NVIDIA Jetson with JetPack 6.2 and ROS 2 Humble.

---

## 🧾 1. Install RealSense SDK (`librealsense`) on JetPack 6.2

### 📦 Install required dependencies

```bash
sudo apt update
sudo apt install -y git cmake build-essential libusb-1.0-0-dev
sudo apt install -y libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev
```

### ⚙️ Set CUDA environment variables

Add to your `.bashrc` (or run directly):

```bash
export PATH=/usr/local/cuda/bin:$PATH
export LD_LIBRARY_PATH=/usr/local/cuda/lib64:$LD_LIBRARY_PATH
export CUDACXX=/usr/local/cuda/bin/nvcc
source ~/.bashrc
```

### 🛠️ Clone and build `librealsense` (version `v2.56.3` compatible with JetPack 6.2)

```bash
cd ~
git clone https://github.com/IntelRealSense/librealsense.git -b v2.56.3
cd librealsense
mkdir build && cd build

cmake .. \
  -DCMAKE_BUILD_TYPE=Release \
  -DFORCE_RSUSB_BACKEND=ON \
  -DBUILD_WITH_CUDA=ON \
  -DBUILD_GRAPHICAL_EXAMPLES=OFF \
  -DBUILD_TOOLS=OFF \
  -DCMAKE_CUDA_COMPILER=/usr/local/cuda/bin/nvcc \
  -DCMAKE_CUDA_ARCHITECTURES=87

make -j$(nproc)
sudo make install
```

---

## 🔧 Add UDEV rules for RealSense

```bash
sudo cp config/99-realsense-libusb.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
sudo usermod -aG video $USER
sudo usermod -aG plugdev $USER
```

Then **unplug and replug** the camera, and test:

```bash
lsusb
rs-enumerate-devices
```

You should see the D435 recognized and listed.

---

## 🤖 Install `realsense2_camera` for ROS 2 Humble

```bash
cd ~/qbo_ws/src
git clone https://github.com/IntelRealSense/realsense-ros.git -b ros2-development
cd realsense-ros
git fetch --all
git checkout -b realsense-v4.56.3 4.56.3

cd ~/qbo_ws
colcon build --symlink-install --packages-select realsense2_camera
colcon build
source install/setup.bash
```

---

## 🎥 Launch the D435 Camera Node

```bash
ros2 launch realsense2_camera rs_launch.py
```

You should see topics like:

```bash
/camera/color/image_raw
/camera/depth/image_rect_raw
/camera/imu
/camera/aligned_depth_to_color/image_raw
```

---

## 🖼️ Visualize in `rqt_image_view`

```bash
rqt_image_view
```

Then select `/camera/color/image_raw` from the dropdown menu to view the RGB stream.

---

✅ You're now ready to use the RealSense D435 with ROS 2 on your Jetson Orin NX!

---

## 🐞 Troubleshooting — Compilation errors in `realsense2_camera`

If you encounter build errors such as:

```text
error: ‘class rs2::motion_frame’ has no member named ‘get_combined_motion_data’
error: ‘class rs2::auto_calibrated_device’ has no member named ‘get_calibration_config’
```

It usually means that your ROS 2 workspace is compiling `realsense2_camera` against an incompatible version of `librealsense2`.

This happens if `ros-humble-librealsense2` is installed from the package manager, and it overrides the manually compiled SDK.

---

### ✅ Solution: Remove conflicting system package and recompile cleanly

1. **Check if the conflicting package is installed**:

```bash
dpkg -l | grep librealsense
```

If you see:

```text
ros-humble-librealsense2
```

→ this must be removed.

2. **Remove the conflicting version**:

```bash
sudo apt remove ros-humble-librealsense2
```

3. **Clean and rebuild your ROS 2 workspace**:

```bash
cd ~/qbo_ws
rm -rf build/ install/ log/
colcon build --symlink-install \
  --packages-select realsense2_camera \
  --cmake-args -DCMAKE_PREFIX_PATH=/usr/local
```

4. **Verify the correct library is linked**:

```bash
ldd install/realsense2_camera/lib/realsense2_camera/realsense2_camera_node | grep librealsense
```

Expected result:

```text
librealsense2.so => /usr/local/lib/librealsense2.so
```

---

### 💡 Tip

Always avoid mixing:
- `librealsense` compiled manually in `/usr/local`  
**with**
- ROS packages prebuilt from APT that ship their own version of `librealsense`.

They will conflict unless you're very strict with `CMAKE_PREFIX_PATH`.

---
