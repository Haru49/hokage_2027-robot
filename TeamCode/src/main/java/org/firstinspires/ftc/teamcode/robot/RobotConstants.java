package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * 実機で合わせる値は、全部このファイルにある。
 *
 * <p>印の意味
 * <ul>
 *   <li>【確認】…名前・向き・寸法。実機と違うと正しく動かない。最初に確かめる。
 *   <li>【調整】…動かしながら決める値。今の値はシムかCADのもの。
 * </ul>
 * 調べ方は docs/robot/実機の手順.md。角度は度、長さはm、回転数はモーター軸のrpm。
 */
public final class RobotConstants {
    private RobotConstants() {
    }

    public static final long MS = 1_000_000L;

    // 練習と接続確認用。モーターの停止指令以外の実機アクチュエーター出力を無効にする。
    static final boolean ACTUATOR_OUTPUTS_ENABLED = false;

    /** 走行モーター4個（REV HD Hex + 遊星ギアボックス + 22T:66Tベルト、車輪100 mm）。 */
    public static final class Drive {
        // 【確認】名前と向き。今まで走っていた CommandBasedTeleOp と同じ動きになる組み合わせ。
        public static final String FRONT_LEFT = "frontLeft", FRONT_RIGHT = "frontRight";
        public static final String REAR_LEFT = "rearLeft", REAR_RIGHT = "rearRight";
        public static final Direction LEFT_DIRECTION = Direction.REVERSE, RIGHT_DIRECTION = Direction.FORWARD;

        public static final double WHEELBASE_M = .210, TRACK_WIDTH_M = .276, WHEEL_DIAMETER_M = .100;
        // 【確認】ギアボックスの実際の比。4:1（REV-41-1602、76:21 = 3.62）。
        // 実機は4:1に変えてある（2026-12-24に確定）。CADの5:1（REV-41-1603）は古い。もし5:1なら 68.0 / 13 にする。
        // 見分け方: 車輪を手で1回転させると、4:1なら約304カウント、5:1なら約439カウント。
        // 間違っていると、実際の速さが指令の約0.7倍か1.4倍になる。
        public static final double GEARBOX = 76.0 / 21;
        public static final double MOTOR_TURNS_PER_WHEEL_TURN = GEARBOX * (66.0 / 22);
        // 【調整】車輪モーターの上限。無負荷は6000。電池が減っても出せる値にする。
        public static final double MAX_MOTOR_RPM = 5000;

        // 【調整】手動の最高速度[m/s]。操作感で変える時は、この1つだけを変える（チーム決定、2026-12-24）。シムも同じ値で動く。
        public static final double MANUAL_SPEED_MPS = 1.5;
        // 【調整】手動の旋回の速さと、LTを引いた時の倍率。
        public static final double MANUAL_TURN_RAD_PER_S = 1.6, SLOW_FACTOR = .40;
        public static final double STICK_DEADBAND = .05;
        // 【調整】1秒あたりに増やせるスティック量（移動、旋回）。小さいほどゆっくり加速する。
        public static final double MOVE_RAMP_PER_S = 1.6, TURN_RAMP_PER_S = 1.8;

        // 【確認】操縦者が向いている方向。0 = 場の+X、90 = 観客席から見て奥。シムの画面は90。
        public static final double RED_DRIVER_FACES_DEG = 0, BLUE_DRIVER_FACES_DEG = 180;

        static double maxWheelSpeed() {
            return MAX_MOTOR_RPM / rpmPerMps();
        }

        static double rpmPerMps() {
            return 60 * MOTOR_TURNS_PER_WHEEL_TURN / (Math.PI * WHEEL_DIAMETER_M);
        }
    }

    /** 撃つボタンを押している間、押されても元の位置へ戻る（PositionHold）。調整の手順は docs/robot/実機の手順.md の作業24。 */
    public static final class Hold {
        // 使うなら true。false にすると、前と同じ「スティックを離したらその場で止まるだけ」になる。
        public static final boolean ENABLED = true;
        // 【調整】戻る強さ。1 m ずれた時の速さ[m/s]。行き過ぎて揺れたら小さく、戻りが遅ければ大きくする。
        public static final double GAIN = 3;
        // 【調整】これより小さいずれ[m]では動かない。止まっている時に細かく震えたら大きくする。
        public static final double DEADBAND_M = .015;
        // 【調整】戻る速さの上限[m/s]。
        public static final double MAX_SPEED_MPS = .8;
        // これより大きく押されたら[m]、戻らずにその場所を新しい目標にする。遠くまで勝手に走って戻らないため。
        public static final double GIVE_UP_M = 1.0;
        // 【調整】向きの戻る強さ、動かない範囲[度]、回る速さの上限[rad/s]。
        public static final double TURN_GAIN = 4, TURN_DEADBAND_DEG = 1.5, MAX_TURN_RAD_PER_S = 1.6;
    }

    /** 回収と給弾で共用するモーター。誰が使うかは IntakeFeedMotor が決める。 */
    public static final class IntakeFeed {
        // 【確認】正の回転で球が機体の中へ進む向き。
        // 回転数はどれもモーター軸の値。ギアボックスは5:1（チーム確認。実際は5.23）なので、出力軸は約1/5.23になる。
        public static final String MOTOR = "intakeMotor";
        public static final Direction DIRECTION = Direction.REVERSE;
        // 【調整】
        public static final double COLLECT_RPM = 2500, FEED_RPM = 2000, REVERSE_RPM = -2000;
    }

    /** 撃つ球（POLLEN）。照準の計算で、空気抵抗を出すのに使う。 */
    public static final class Ball {
        // 直径[m]と重さ[kg]。公式の値（重さは販売元の公称0.055ポンド）。
        public static final double DIAMETER_M = .071, MASS_KG = .0249;
        // 【調整】空気抵抗の係数。0にすると抵抗なしの計算に戻る。教科書の、なめらかな球の値で、穴のある実物では測っていない。
        // 近くは入るのに、遠くだけ手前に落ちるなら大きくする。近くも遠くも同じように外れる時は、Shooter.BALL_MPS_PER_RPM を直す。
        public static final double DRAG_COEFFICIENT = .47;
        // 空気の重さ[kg/m³]。約20℃の部屋の値。
        public static final double AIR_DENSITY = 1.2;
    }

    public static final class Shooter {
        // 【確認】正の回転で球が前へ飛ぶ向き。
        public static final String MOTOR = "shootMotor";
        public static final Direction DIRECTION = Direction.REVERSE;

        // ---- 回転数を保つ（計算のしかたは FlywheelPower、数字の出し方は docs/robot/シューターの落ち込み.md） ----
        // 出力 = START_POWER + POWER_PER_RPM × 目標 + POWER_PER_RPM_ERROR × (目標 − 今)。電池12 Vの時の値で、減った分は自動で補正する。
        // 【調整】上の2つは「Hokage 点検」の shootMotor で測ると画面に出る。今の値はモーターの公式の値と、仮定した摩擦からの計算。
        public static final double START_POWER = .074, POWER_PER_RPM = 1.59e-4;
        // 【調整】大きいほど速く戻る。大きすぎると、球を撃っていない時も回転数がふらつく。ふらついたら半分にする。
        public static final double POWER_PER_RPM_ERROR = 4e-4;
        // 【調整】目標よりこれだけ下がったら、球が1個通ったと考える。測った回転数は約43ずつしか変わらないので、150より小さくしない。
        public static final double BALL_DROP_RPM = 200;
        // 次の球が届く頃に、まだこれより遅ければ給弾を待つ。待つのは長くても LONGEST_SPEED_WAIT。
        public static final double RECOVERED_RPM = 150;
        // 【調整】球が通ってから、次の球がまだ届かない時間（計算では1発0.37秒）と、その後に待つ一番長い時間。
        public static final long NEXT_BALL_TRAVEL = 220 * MS, LONGEST_SPEED_WAIT = 200 * MS;

        // 【調整】球の初速 ÷ モーター回転数。シムの仮定（5500 rpmで5.6 m/s）。飛距離が全体に合わない時はここ。
        public static final double BALL_MPS_PER_RPM = 5.6 / 5500;
        public static final double MIN_RPM = 2500, MAX_RPM = 6000;
        // ふだんの回転数の上限は、電池の電圧から計算する（Launcher の easyRpm）。
        //   1 ふだんの上限: 電池が PLANNED_VOLTS まで下がっても保てる回転数より、SPARE_RPM だけ遅い所。入る角度があれば、必ずこの中から選ぶ。
        //   2 遠くて1では入らない時だけ: 1を超える分が一番少ない角度を選ぶ。球で落ちた後、戻るのが遅くなる。
        //     今の電池で出せない回転数でも、撃つのはやめない（手前に落ちることがある）。画面の「シューター」に ⚠ が出る。
        // 【調整】足回りや回収も回すと、電池は11 Vくらいまで下がる（チームの見立て、2026-12-24）。
        public static final double PLANNED_VOLTS = 11, SPARE_RPM = 200;

        // 撃ち始めに1回だけ見る条件。撃っている間は見ない。
        public static final double RPM_TOLERANCE = 100, TURRET_START_ERROR_DEG = 3, HOOD_TOLERANCE_DEG = .75;
        public static final long MIN_HOLD = 100 * MS;
        // 【調整】これだけ待っても条件がそろわなければ、そのまま撃つ。
        public static final long FIRE_ANYWAY_AFTER = 1500 * MS;
        // 撃っている間に照準がこれより外れたら、戻るまで給弾だけ止める。
        public static final double TURRET_PAUSE_ERROR_DEG = 15;
        // 強制発射(RT)は、球が詰まらない回転数になるまで長くてもこの時間だけ待つ。
        public static final double FORCED_MIN_RPM = 2000;
        public static final long FORCED_MAX_WAIT = 800 * MS;
        // ボタンを離してからシューターを止めるまで。
        public static final long STOP_DELAY = 500 * MS;

        // 位置が分からない時と、固定撃ちを選んだ時の値（タレットは正面）。HIVEの口の中心まで1.0 mの所から入る計算の値。
        // 球の速さや抵抗係数を実測で直したら、1.0 mに置いて画面の「狙い」に出る値へ書き直す。
        public static final double PRESET_HOOD_DEG = 7.5, PRESET_RPM = 5300;
        // 十字キー1回ぶんの微調整と、その上限。
        public static final double TRIM_BEARING_DEG = 1, MAX_TRIM_BEARING_DEG = 15;
        public static final double TRIM_RPM = 50, MAX_TRIM_RPM = 600;

        // 発射口の位置（CAD）。タレットの軸から見た前・上[m]と、フード0°の発射角。
        static final double HOOD_AXIS_FORWARD = .058, HOOD_AXIS_HEIGHT = .1919;
        static final double RELEASE_FORWARD = -.059, RELEASE_UP = .086, ELEVATION_DEG = 77;
        // CELLの口で、中心からこれだけずれても入るとみなす距離と、口へ向かう角度の余裕。
        static final double USABLE_HALF_HEIGHT = .08, MIN_ENTRY = .45;
    }

    /**
     * フード（AndyMark am-5217a、High Speed 5回転サーボ）。一番下が0°、上げると正。
     * メーカーの値: 500〜2500 µsで1800°動く。6 Vで60°あたり0.05秒（約200 rpm）、止まる力は7 kgf·cm。
     */
    public static final class Hood {
        public static final String SERVO = "hoodServo";
        // 【確認】フードが一番下（0°）の時のサーボの指令値（0〜1）。「Hokage 点検」の hoodServo で読んで、ここに書く。
        // ギアの遊びがあるので、「ゆっくり上げて、フードが動き始める時の値」を使う。
        public static final double BOTTOM_POSITION = 0.0;
        // 【確認】指令値を増やすとフードが上がるなら true、下がるなら false。逆に動く時は、ここだけを変える。
        public static final boolean INCREASING_RAISES = true;
        // 指令値の数え方。0.0の場所を決めた時（2026-12-14）のまま変えない。変えると BOTTOM_POSITION も測り直しになる。
        public static final Servo.Direction DIRECTION = Servo.Direction.REVERSE;
        // 指令0から1で、サーボが回る角度。1800° × 1800/2000 = 1620°。
        // サーボは500〜2500 µsで1800°、SDK標準は600〜2400 µsだけを使うため。
        public static final double SERVO_DEG_PER_COMMAND = 1620;
        // 【確認】フードを1°上げるのに、サーボを何度回すか。今は歯車の比 240:36 = 6.67（CAD）。
        // 実機では、一番下から上までサーボが約200°動いた（チーム、2026-12-18。ギアの遊びも入っていそうな値）。
        // 6.67のままなら200°はフード30°で、CADの上限26°（サーボ173°）と合わない。フードの角度を測って確かめる。
        // 測ったら「上までのサーボの角度 ÷ 上でのフードの角度」にする。例: 200°で26°なら 7.69。
        public static final double SERVO_DEG_PER_HOOD_DEG = 240.0 / 36;
        // 【確認】フードの上限。CADの値。これより上は指令しない。
        public static final double MAX_DEG = 26;

        /** フード1°ぶんの指令値。下げる向きに増えるサーボなら負。今は +0.00412。 */
        public static double commandPerDeg() {
            return (INCREASING_RAISES ? 1 : -1) * SERVO_DEG_PER_HOOD_DEG / SERVO_DEG_PER_COMMAND;
        }

        /** 上限まで上げる指令値。今は0.107。0〜1から外れる時は、一番下の値か向きが違う。 */
        public static double topPosition() {
            return BOTTOM_POSITION + MAX_DEG * commandPerDeg();
        }
        // 【調整】フードが1秒に動く角度。角度を読む線（サーボの4本目）はまだつないでいないので、指令からの時間で到着を判断する。
        // メーカーの速さから計算すると、6 Vで何も付けない時に180°/秒。Hubの5 Vで重さが付いた時の速さは未確認なので、
        // 測るまでは遅めの60にしておく（26°で0.43秒）。速すぎる値にすると、着く前に撃ってしまう。
        public static final double SPEED_DEG_PER_S = 60;
    }

    /** 回収アーム。上げて床の球、下ろしてFLOWERの球を取る。 */
    public static final class Arm {
        public static final String SERVO = "arm";
        // 【確認】必ず測る。NaN の間は、壊さないように腕を動かさない。「Hokage 点検」で調べる。
        // 上は開き切った130°の値にする。CADでは78〜126°にあると腕が前カメラに写る。下（0°）は写らない。
        public static final double UP_POSITION = Double.NaN, DOWN_POSITION = Double.NaN;
    }

    /** タレット。正面が0°、左が正。 */
    public static final class Turret {
        // 【確認】正の回転で左へ回る向き。
        public static final String MOTOR = "turret";
        public static final Direction DIRECTION = Direction.FORWARD;
        // モーターが何回転するとタレットが1回転するか。ギアボックスは5:1（チーム確認、2026-12-24）。
        // REVの5:1は、実際の歯数だと68:13 = 5.23（メーカーの表）。その先の歯車24:125はCADの値。
        // 【確認】モーターがHD Hex（1回転28カウント）なら、左へ90°手で回すと約191カウント。違えば歯車かモーターが違う。
        public static final double MOTOR_TURNS_PER_TURN = 5.23 * 125 / 24;
        // 【確認】タレットの可動範囲。変える時はこの1行だけでよい。
        // CADでは±180°まで部品は当たらない。配線が張らないかは、実機で手で回して確かめる。
        public static final double MIN_DEG = -180, MAX_DEG = 180;
        // 【調整】真後ろの境目での行ったり来たりを防ぐ。端を STAY まで越えても端で待つ。
        // LEAVE までなら WAIT の間だけ待つ。それより越えたら、反対回りでほぼ1周して回り直す。
        public static final double SEAM_STAY_DEG = 2, SEAM_LEAVE_DEG = 10;
        public static final long SEAM_WAIT = 300 * MS;
        // 【調整】最高速度、減速度、1°ずれた時の速度、そろったとみなす誤差。
        public static final double MAX_DEG_PER_S = 200, DECELERATION_DEG_PER_S2 = 800, GAIN = 10, TOLERANCE_DEG = .5;
        // 【調整】HubのPIDF {P, I, D, F}。null ならSDKの標準値のまま。
        public static final double[] PIDF = null;
        // 【調整】正面を決め直した時、前回の正面とこれだけ違ったら[度]警告を出す。推定値（エンコーダーは1カウント0.47°）。
        static final double FRONT_SHIFT_WARNING_DEG = 1.5;
        // 手動（BACK+十字左右）と、範囲の外から戻る時の速度。
        public static final double SLOW_DEG_PER_S = 20;
        public static final long MAX_SAMPLE_AGE = 100 * MS, STALL_TIME = 250 * MS;
        // 軸の位置。車輪4個の中心から後ろへ30 mm。
        static final double AXIS_FORWARD_M = -.030;
    }

    /** REV Blinkin。接続しなくても動く。 */
    public static final class Light {
        // Robot ConfigurationではHubのサーボポートに「REV Blinkin LED Driver」として登録する。
        public static final String DEVICE = "statusLight";
    }

    public static final class Pinpoint {
        // 【確認】名前、ポッドの向き。前へ押すとX、左へ押すとYが増えること。
        public static final String DEVICE = "pinpoint";
        public static final boolean X_POD_REVERSED = false, Y_POD_REVERSED = false;
        // 【確認】CADの値。前後ポッドは中心から左へ65 mm、左右ポッドは後ろへ80 mm。
        public static final double X_POD_LEFT_MM = 65, Y_POD_FORWARD_MM = -80;
        // これより短い途切れは、最後の位置と向きのまま続ける。
        public static final long USE_LAST_POSE_FOR = 200 * MS;
        // これより長く途切れたまま走ったら、計算の照準をやめて固定撃ちにする。
        public static final long AIM_WITH_LAST_POSE_FOR = 1000 * MS;
    }

    /** Control Hubの中のIMU。Pinpointが途切れた時の、向きの予備。 */
    public static final class HubImu {
        public static final String DEVICE = "imu";
        // 【確認】Control Hubの取り付けの向き。REVのロゴの面と、USBの口が、機体のどちらを向いているか。
        // まだ誰も測っていない仮の値。「Hokage 点検」の「IMU」で、機体を左へ90°回して +90° になる組に直す。
        public static final RevHubOrientationOnRobot.LogoFacingDirection LOGO = RevHubOrientationOnRobot.LogoFacingDirection.UP;
        public static final RevHubOrientationOnRobot.UsbFacingDirection USB = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
    }

    /** カメラ2台。位置は車輪4個の中心から前・左・高さ[m]。向きは左、上が正[度]。 */
    public static final class Camera {
        // 【確認】名前と取り付け位置・角度。CADのカメラカバーの穴と照合済み（向きは一致、中心のずれ0.6 mm以内。穴から5 mm奥をレンズと仮定）。
        public static final String FRONT = "frontCam", REAR = "rearCam";
        static final double[] FRONT_MOUNT = {.176, .001, .191, 0, 45}, REAR_MOUNT = {-.159, -.144, .138, 150, 45};
        // 【確認】どこに付いているか。false = 車体に固定、true = タレットと一緒に回る（上の値はタレットが正面の時のもの）。
        // CADとチームの記録では2台とも車体。実物と違うと位置が大きくずれる。タレットだけを手で90°回し、画面の「位置」が動かなければ正しい。
        public static final boolean FRONT_ON_TURRET = false, REAR_ON_TURRET = false;
        // HIVEのタグが写る範囲の中心[度]。機体から見たHIVEの向きで、左が正。シムの形で計算した値（前は左右約45°、後ろは左110°〜右160°）。
        static final double FRONT_VIEW_CENTER = 0, REAR_VIEW_CENTER = 155;
        static final int WIDTH = 1280, HEIGHT = 800;
        // 【調整】レンズの値 fx, fy, cx, cy。今は理想のレンズの計算値。校正した値に替えると距離が合う。
        static final double[] LENS = {914, 914, 640, 400};
        // 小さいほど遠くのタグが見え、大きいほど処理が速い。
        static final float DECIMATION = 2;

        static final long MAX_AGE = 300 * MS, MAX_PINPOINT_GAP = 150 * MS;
        public static final long PAIR_WINDOW_NANOS = 40 * MS;
        public static final double MAX_DISAGREEMENT_METERS = .12;
        public static final double MAX_RESET_YAW_DISAGREEMENT_DEG = 5;
        // 相手のフレームと角度・Pinpointの後側サンプルを待つ。上の撮影時刻差とは別。
        static final long FRAME_HOLD_NANOS = 80 * MS;
        // 位置の補正に使うタグの距離[m]、位置を1回に直す割合、普段の補正として受け入れるずれ[m]。
        static final double MAX_RANGE = 3.0, GAIN = .5, MAX_CORRECTION = .20;
        // タグの高さが、上がった端か下がった端のどちらかにこの幅[m]で合えば、傾きを決める。両端の差は0.36 m。
        static final double HIVE_HEIGHT_TOLERANCE = .13, HIVE_STEADY = .05;
        static final long HIVE_STEADY_WINDOW = 500 * MS;
        // 速く動いている時のタグは、傾きには使うが位置の補正には使わない。
        static final double MAX_SPEED_MPS = 1.0, MAX_TURN_DEG_PER_S = 60;
        static final float MIN_DECISION_MARGIN = 20;
        // 最後にタグで位置を直してから、この間は「タグで補正中」と表示する。
        static final long CORRECTED_FOR = 500 * MS;
        // 【調整】タグで直さないままこれだけ走ったら[m]「向きは信用できない」と表示する。表示だけで、発射は止めない。推定値。
        static final double TRUST_WITHOUT_TAG_M = 2.0;
    }

    public static final class Auto {
        // 【調整】球1個を送るのにかかる時間と、最後の球が出るまでの余裕[秒]。球のセンサーは今は付けないので時間で数える（足す場所は BallEstimate）。
        public static final double SECONDS_PER_BALL = .45, LAST_BALL_SECONDS = .3;
        public static final int CAPACITY = 4;
        // 【調整】目標へ向かう強さ。
        static final double MAX_TURN_RAD_PER_S = 3.0, POSITION_GAIN = 4, HEADING_GAIN = 5;
        static final double POSITION_TOLERANCE_M = .02, HEADING_TOLERANCE_DEG = 1.5;
        // 【調整】加速と減速[m/s²]、旋回の加速[rad/s²]。推定値。実機で車輪がすべるなら小さくする。
        static final double ACCELERATION = 3.0, TURN_ACCELERATION = 12;
        // 【調整】走って着いてから撃ち始めるまで[秒]。着いた直後の球だけ横へそれるなら大きくする。
        public static final double SETTLE_SECONDS = .2;
        // 壁に当てた時に直してよいずれ[m]。これより大きければ別の物に当たったと考える。
        static final double MAX_WALL_CORRECTION_M = .15;
    }
}
