# new_arm_moveit_config

6軸アームを ROS 2 Humble、Gazebo Sim（Fortress）、MoveIt Servo で動かすための設定パッケージです。

## Gazebo の起動

ビルド済みの場合は、ROS 2 とワークスペースの環境を読み込んでから起動します。

```bash
cd ~/Arm_siml_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch new_arm_moveit_config demo_gazebo.launch.py
```

まだビルドしていない場合は、ROS 2 と依存パッケージを用意したうえで、ワークスペース直下の `build_sim.sh` を実行します。完了したら上の起動コマンドを実行します。

```bash
cd ~/Arm_siml_ws
source /opt/ros/humble/setup.bash
./build_sim.sh
```

起動すると、Gazebo の `empty.sdf` にアームが配置され、関節コントローラー、MoveIt Servo、ゲームコントローラー入力、RViz が起動します。終了するには起動した端末で `Ctrl+C` を押します。

### コントローラー設定ファイルの参照先

[config/new_arm.urdf.xacro](config/new_arm.urdf.xacro) の Gazebo プラグインは、`<parameters>` で `/home/yuichiro/ws_moveit/install/new_arm_moveit_config/share/new_arm_moveit_config/config/ros2_controllers.yaml` を参照しています。[このワークスペースの設定](config/ros2_controllers.yaml) を Gazebo に読ませるには、同タグの値を `$(find new_arm_moveit_config)/config/ros2_controllers.yaml` に変更します。Xacro が起動時に読み込んだパッケージの配置先に展開します。

## PlotJuggler で関節角度を比較する

Gazebo が起動したら、別の端末で次を実行します。

```bash
cd ~/Arm_siml_ws
./plot_arm.sh
```

起動時の「Start Streaming?」で **Yes** を選び、トピック選択画面で `/new_arm/controller_state` が選択されていることを確認して **OK** を押します。

**J1〜J6** の各タブに関節名が表示され、目標角度（青、`reference.positions`）と実測角度（橙、`feedback.positions`）を同じグラフ上で比較できます。単位は rad です。タブの順序は [コントローラーの関節設定](config/ros2_controllers.yaml) に対応します。

## 変更できる動特性パラメーター

| 項目 | パラメーターと効果 | 設定場所・現在値 |
| --- | --- | --- |
| 関節のクーロン摩擦 | `friction`。回転に逆らう摩擦トルク［N·m］ | [joint_friction.yaml](config/joint_friction.yaml)。全6軸で `0.0` |
| 関節の粘性抵抗 | `damping`。角速度に比例する抵抗の係数［N·m·s/rad］ | [joint_friction.yaml](config/joint_friction.yaml)。全6軸で `0.1` |
| 関節のばね | `spring_stiffness`［N·m/rad］、`spring_reference`［rad］。基準角度に戻すばねの剛性と基準角度 | SDFormat の `<joint><axis><dynamics>` |
| 関節の制限 | `lower`、`upper`［rad］、`velocity`［rad/s］、`effort`［N·m］。可動域、角速度上限、トルク上限 | トルク上限は [joint_effort_limits.yaml](config/joint_effort_limits.yaml) で全6軸 `10.0`。可動域と速度上限は [URDF](../new_arm_description/urdf/new_arm.urdf) の `<joint><limit>` で、速度は全6軸 `1.0` |
| リンクの質量・重心・慣性 | `mass`［kg］、`com_xyz`［m］、`inertia`［kg·m²］。重力トルクや加減速時の応答に影響 | Gazebo で使う質量と重心は [link_inertials.yaml](config/link_inertials.yaml)。慣性テンソルは URDF の各 `<link><inertial>` |
| 接触形状・表面摩擦 | `<collision>` の形状、`mu1`、`mu2`。接触位置と、接触面の2方向の滑り方に影響 | 形状は URDF、摩擦係数は [Gazebo 用 Xacro](config/new_arm.urdf.xacro) のリンク設定。`c_1` から `c_hand` まで両方向とも `0.5` |
| 接触の反発 | `restitution_coefficient`。衝突時のはね返りの大きさ | SDFormat の `<collision><surface><bounce>` |
| 重力・時間刻み | `gravity`［m/s²］、`max_step_size`［s］。重力加速度と物理計算の時間刻み | ワールドの SDF。独自のワールドを使う場合は [demo_gazebo.launch.py](launch/demo_gazebo.launch.py) の `world_file` を変更 |
| 位置指令の追従 | `position_proportional_gain` と `update_rate`。目標角度への追従の速さに影響 | ゲインは Gazebo プラグインの設定で、起動ログでは `0.1`。制御周期は [ros2_controllers.yaml](config/ros2_controllers.yaml) の `update_rate: 100` Hz |

`friction` は関節軸の摩擦トルクです。`mu1` と `mu2` は床や物体に触れたときに効く、表面の摩擦係数です。接触パラメーターの対応は物理エンジンによって異なります。 [SDFormat の関節仕様](https://sdformat.org/spec/1.9/joint/) · [URDF の Gazebo 拡張](https://sdformat.org/tutorials/?tut=sdformat_urdf_extensions) · [SDFormat の接触仕様](https://sdformat.org/spec/1.9/collision/)

現在は [位置指令インターフェース](config/new_arm.ros2_control.xacro) を使用しています。モーターが必要とするトルクを評価する場合は、トルクを直接与える `effort` 指令での評価が可能です。 [gz_ros2_control の指令インターフェース](https://control.ros.org/humble/doc/gz_ros2_control/doc/index.html#notes-on-the-command-interface)

### リンクの質量と重心の記述例

[link_inertials.yaml](config/link_inertials.yaml) にリンク名ごとに `mass` と `com_xyz` を指定します。たとえば第2リンクを 0.15 kg、重心をリンク原点から X 方向に 5 cm とする場合は、次のように変更します。

```yaml
c_2:
  mass: 0.15
  com_xyz: [0.05, 0.0, 0.0]
```

`demo_gazebo.launch.py` は起動時にこの YAML を読み込みます。記載のないリンクは URDF の値を使います。質量や重心の変更に合わせて慣性テンソルも更新する場合は、URDF の `<inertia>` を編集します。

### 関節トルク上限と摩擦の記述例

[joint_effort_limits.yaml](config/joint_effort_limits.yaml) に、関節名ごとのトルク上限［N·m］を記述します。第1関節の上限を 2.5 N·m にする例です。

```yaml
base_link_to_c_1: 2.5
```

[joint_friction.yaml](config/joint_friction.yaml) に、関節名ごとのクーロン摩擦と粘性抵抗を記述します。第1関節の摩擦トルクを 0.05 N·m にする例です。

```yaml
base_link_to_c_1:
  friction: 0.05
  damping: 0.1
```

`demo_gazebo.launch.py` が起動時に読み込み、生成する URDF の `<limit effort="…">` と `<dynamics>` に反映します。記載を省略した関節や摩擦の項目には URDF の値が使われます。MoveIt の計画用制限は [joint_limits.yaml](config/joint_limits.yaml) で管理します。

設定変更後は Gazebo を起動し直します。`--symlink-install` でインストールされた設定ファイルは再起動時に読み込まれます。設定ファイルがコピーされる方式でビルドした場合は、再ビルドしてから起動します。
