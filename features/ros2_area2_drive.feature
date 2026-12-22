Feature: 公式図面準拠フィールドでの4輪オムニURDF・ROS 2制御ノードによるエリア2進入
  公式図面（700x700mmスタートゾーン, 木枠38x89mm）に準拠したフィールド上で、
  4輪45度オムニURDFモデル（車輪径125mm）をROS 2制御ノード（ros_gz_bridge経由）で
  自律移動させ、エリア2進入（+10点条件）と安全制約を満たすことを確認する。

  Scenario: 4輪オムニURDF/Xacroから展開したモデルと公式準拠ワールドに文法エラーがないこと
    Given 4輪オムニロボットのXacro定義 "sim/robot/harurobo.urdf.xacro" が存在する
    When Xacroを展開してSDFへ変換しワールドを含めてバリデーションする
    Then 終了コードが 0 であり構文エラーが報告されないこと

  Scenario: ROS 2制御ノードがros_gz_bridge経由でエリア2へ自律進入できること
    Given 公式準拠フィールドと4輪オムニロボットのワールド "sim/worlds/field_with_robot.sdf" が存在する
    When ros_gz_bridge と ROS 2 のエリア2進入制御ノードを起動して自律走行させる
    Then ロボットがエリア2へ進入し4輪オムニ目標角速度が出力され相手コートへ進入せず転倒しないこと
