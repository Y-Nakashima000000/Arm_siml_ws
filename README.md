# Arm_siml_ws

AOSAGI の6軸アームを Gazebo Sim と MoveIt 2 で動かすシミュレーション用 ROS 2 ワークスペースです。手順は Ubuntu 22.04、ROS 2 Humble、Gazebo Fortress を対象にしています。

## 別の PC に導入する

1. [ROS 2 Humble の Ubuntu 向け手順](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)に従って ROS の APT リポジトリを設定し、`ros-humble-desktop` をインストールします。
2. ビルドツールとシミュレーションに必要な ROS パッケージをインストールします。Humble の `ros-gz` は [Gazebo Fortress と互換](https://gazebosim.org/docs/fortress/ros_installation/)です。

   ```bash
   sudo apt update
   sudo apt install git ros-dev-tools ros-humble-moveit ros-humble-ros-gz \
     ros-humble-gz-ros2-control ros-humble-joint-state-broadcaster \
     ros-humble-joint-trajectory-controller ros-humble-joy
   ```

3. 新しい端末で取得し、依存関係をインストールします。MoveIt 2、SRDFDOM、Launch Param Builder のソースはこのリポジトリに含まれています。初回だけ、rosdep が未初期化なら `sudo rosdep init` を実行します。

   ```bash
   cd ~
   git clone https://github.com/Y-Nakashima000000/Arm_siml_ws.git
   cd Arm_siml_ws
   source /opt/ros/humble/setup.bash
   rosdep update
   rosdep install --from-paths src --ignore-src --rosdistro humble -y
   ```

## ビルドする

```bash
cd ~/Arm_siml_ws
source /opt/ros/humble/setup.bash
./build_sim.sh
source install/setup.bash
colcon build --symlink-install --packages-select new_arm_run_move_group --cmake-args -DBUILD_TESTING=OFF
```

`build_sim.sh` はアームの Gazebo 用設定と同梱の MoveIt Servo をビルドします。続く `colcon build` は箱の登録と名前付き姿勢への移動に使うノードをビルドします。

## Gazebo と RViz を起動する

```bash
cd ~/Arm_siml_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch new_arm_moveit_config demo_gazebo.launch.py
```

Gazebo にアームが出現し、コントローラー、MoveIt Servo、RViz が順に起動します。別端末で同じ ROS 環境を読み込み、`ros2 control list_controllers` を実行すると、`joint_state_broadcaster` と `new_arm` の状態を確認できます。終了は起動した端末で `Ctrl+C` です。

## 障害物の表示と名前付き姿勢

Gazebo を起動したまま、別の端末で次を実行すると、アームを動かさずに `box1` を登録できます。

```bash
cd ~/Arm_siml_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch new_arm_run_move_group move_group_interface.launch.py pose:=none
```

`Added 'box1' to the planning scene` と出たら、RViz の **Displays → MotionPlanning → Scene Geometry** で箱を確認できます。箱は MoveIt の経路計画用です。Gazebo の画面で物理的な箱を表示する場合はワールドにも追加します。

`pose:=Init`（大文字の I）を指定すると、箱の登録後に初期姿勢への軌道を計画し、成功した場合はシミュレーションで実行します。設定ファイルや PlotJuggler の使い方は [new_arm_moveit_config の README](src/new_arm_moveit_config/README.md) を参照してください。
