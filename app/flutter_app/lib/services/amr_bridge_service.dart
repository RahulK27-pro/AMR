import 'dart:async';
import 'dart:convert';
import 'package:http/http.dart' as http;
import 'package:web_socket_channel/web_socket_channel.dart';

// ---------------------------------------------------------------------------
// Data models
// ---------------------------------------------------------------------------

class ApiResult {
  final bool ok;
  final String? error;
  final int? statusCode;
  final Map<String, dynamic>? data;

  const ApiResult({
    required this.ok,
    this.error,
    this.statusCode,
    this.data,
  });
}

class MapMetadata {
  final String mapName;
  final double resolution;
  final double originX;
  final double originY;
  final int width;
  final int height;

  const MapMetadata({
    required this.mapName,
    required this.resolution,
    required this.originX,
    required this.originY,
    required this.width,
    required this.height,
  });

  factory MapMetadata.fromJson(Map<String, dynamic> j) => MapMetadata(
        mapName: (j['map_name'] as String?) ?? 'hospital_map',
        resolution: (j['resolution'] as num?)?.toDouble() ?? 0.05,
        originX: (j['origin_x'] as num?)?.toDouble() ?? -8.5,
        originY: (j['origin_y'] as num?)?.toDouble() ?? -6.5,
        width: (j['width'] as num?)?.toInt() ?? 340,
        height: (j['height'] as num?)?.toInt() ?? 260,
      );
}

class TelemetryLimits {
  final double maxLinear;
  final double minLinear;
  final double defaultLinear;
  final double linearStep;
  final double maxAngular;
  final double minAngular;
  final double defaultAngular;
  final double angularStep;

  const TelemetryLimits({
    required this.maxLinear,
    required this.minLinear,
    required this.defaultLinear,
    required this.linearStep,
    required this.maxAngular,
    required this.minAngular,
    required this.defaultAngular,
    required this.angularStep,
  });

  factory TelemetryLimits.fromJson(Map<String, dynamic> j, {bool hardware = false}) {
    final fallbackMaxLin = hardware ? 0.45 : 0.80;
    final fallbackMaxAng = hardware ? 2.00 : 1.80;
    return TelemetryLimits(
      maxLinear: (j['max_linear'] as num?)?.toDouble() ?? fallbackMaxLin,
      minLinear: (j['min_linear'] as num?)?.toDouble() ?? 0.04,
      defaultLinear: (j['default_linear'] as num?)?.toDouble() ?? (hardware ? 0.18 : 0.64),
      linearStep: (j['linear_step'] as num?)?.toDouble() ?? (hardware ? 0.02 : 0.05),
      maxAngular: (j['max_angular'] as num?)?.toDouble() ?? fallbackMaxAng,
      minAngular: (j['min_angular'] as num?)?.toDouble() ?? 0.20,
      defaultAngular: (j['default_angular'] as num?)?.toDouble() ?? (hardware ? 0.80 : 1.44),
      angularStep: (j['angular_step'] as num?)?.toDouble() ?? (hardware ? 0.10 : 0.15),
    );
  }
}

class ImuData {
  final double roll, pitch, yaw;
  const ImuData({required this.roll, required this.pitch, required this.yaw});
  factory ImuData.fromJson(Map<String, dynamic> j) => ImuData(
        roll: (j['roll'] as num?)?.toDouble() ?? 0,
        pitch: (j['pitch'] as num?)?.toDouble() ?? 0,
        yaw: (j['yaw'] as num?)?.toDouble() ?? 0,
      );
  static const zero = ImuData(roll: 0, pitch: 0, yaw: 0);
}

class MissionData {
  final String? state;
  final int current, total;
  final String? goalNode;
  const MissionData({this.state, this.current = 0, this.total = 0, this.goalNode});
  factory MissionData.fromJson(Map<String, dynamic> j) => MissionData(
        state: j['state'] as String?,
        current: (j['current'] as num?)?.toInt() ?? 0,
        total: (j['total'] as num?)?.toInt() ?? 0,
        goalNode: j['goal_node'] as String?,
      );
}

class Telemetry {
  final String mode;
  final bool estopActive;
  final TelemetryLimits? limits;
  final Map<String, dynamic>? motorFault;
  final String? activeMap;
  final Map<String, dynamic>? localizationStatus;
  final Map<String, dynamic>? hardwareLink;
  final Map<String, dynamic>? systemStatus;
  final Map<String, dynamic>? activePlaceNav;
  final double x, y, yaw;
  final double linear, angular;
  final double? minObstacleDist;
  final String navState;
  final ImuData imu;
  final List<List<double>> path;
  final String? obstacleAlert;
  final MissionData mission;
  final List<double> scan;
  final double scanAngleMin, scanAngleInc;
  final double? ts;

  const Telemetry({
    required this.mode,
    required this.estopActive,
    required this.limits,
    required this.motorFault,
    required this.activeMap,
    required this.localizationStatus,
    required this.hardwareLink,
    required this.systemStatus,
    required this.activePlaceNav,
    required this.x,
    required this.y,
    required this.yaw,
    required this.linear,
    required this.angular,
    required this.minObstacleDist,
    required this.navState,
    required this.imu,
    required this.path,
    required this.obstacleAlert,
    required this.mission,
    required this.scan,
    required this.scanAngleMin,
    required this.scanAngleInc,
    required this.ts,
  });

  factory Telemetry.fromJson(Map<String, dynamic> j) {
    final mode = (j['mode'] as String?) ?? 'sim';
    final pose = j['pose'] as Map<String, dynamic>? ?? {};
    final vel = j['velocity'] as Map<String, dynamic>? ?? {};
    final imuJ = j['imu'] as Map<String, dynamic>?;
    final msJ = j['mission'] as Map<String, dynamic>?;
    final limJ = j['limits'] as Map<String, dynamic>?;
    final navState = j['nav_state'] as String? ?? 'UNKNOWN';

    List<List<double>> path = [];
    if (j['path'] is List) {
      for (final p in (j['path'] as List)) {
        if (p is List && p.length >= 2) {
          path.add([(p[0] as num).toDouble(), (p[1] as num).toDouble()]);
        }
      }
    }

    List<double> scan = [];
    if (j['scan'] is List) {
      scan = (j['scan'] as List).map((v) => (v as num).toDouble()).toList();
    }

    return Telemetry(
      mode: mode,
      estopActive: (j['estop_active'] as bool?) ?? (navState == 'ESTOP'),
      limits: limJ != null
          ? TelemetryLimits.fromJson(limJ, hardware: mode == 'hardware')
          : null,
      motorFault: j['motor_fault'] is Map<String, dynamic>
          ? Map<String, dynamic>.from(j['motor_fault'] as Map)
          : null,
      activeMap: j['active_map'] as String?,
      localizationStatus: j['localization_status'] is Map<String, dynamic>
          ? Map<String, dynamic>.from(j['localization_status'] as Map)
          : null,
      hardwareLink: j['hardware_link'] is Map<String, dynamic>
          ? Map<String, dynamic>.from(j['hardware_link'] as Map)
          : null,
      systemStatus: j['system_status'] is Map<String, dynamic>
          ? Map<String, dynamic>.from(j['system_status'] as Map)
          : null,
      activePlaceNav: j['active_place_nav'] is Map<String, dynamic>
          ? Map<String, dynamic>.from(j['active_place_nav'] as Map)
          : null,
      x: (pose['x'] as num?)?.toDouble() ?? 0,
      y: (pose['y'] as num?)?.toDouble() ?? 0,
      yaw: (pose['yaw'] as num?)?.toDouble() ?? 0,
      linear: (vel['linear'] as num?)?.toDouble() ?? 0,
      angular: (vel['angular'] as num?)?.toDouble() ?? 0,
      minObstacleDist: (j['min_obstacle_dist'] as num?)?.toDouble(),
      navState: navState,
      imu: imuJ != null ? ImuData.fromJson(imuJ) : ImuData.zero,
      path: path,
      obstacleAlert: j['obstacle_alert'] as String?,
      mission: msJ != null ? MissionData.fromJson(msJ) : const MissionData(),
      scan: scan,
      scanAngleMin: (j['scan_angle_min'] as num?)?.toDouble() ?? -3.14159,
      scanAngleInc: (j['scan_angle_inc'] as num?)?.toDouble() ?? 0.0174,
      ts: (j['ts'] as num?)?.toDouble(),
    );
  }
}

// ---------------------------------------------------------------------------
// Service
// ---------------------------------------------------------------------------

class AmrBridgeService {
  final String baseUrl;

  WebSocketChannel? _channel;
  Timer? _reconnectTimer;
  bool _disposed = false;
  int _wsGen = 0;

  final _telemetryController = StreamController<Telemetry>.broadcast();
  final _connController = StreamController<bool>.broadcast();

  AmrBridgeService(this.baseUrl);

  Stream<Telemetry> get telemetryStream => _telemetryController.stream;
  Stream<bool> get connectionStream => _connController.stream;

  Uri get _httpBase {
    final trimmed = baseUrl.trim();
    final normalized = trimmed.contains('://') ? trimmed : 'http://$trimmed';
    return Uri.parse(normalized);
  }

  String get _basePath {
    final p = _httpBase.path;
    return p.endsWith('/') ? p.substring(0, p.length - 1) : p;
  }

  Uri _buildHttpUri(String path, [Map<String, String>? queryParameters]) {
    final cleanPath = path.startsWith('/') ? path : '/$path';
    return _httpBase.replace(
      path: '$_basePath$cleanPath',
      queryParameters: (queryParameters != null && queryParameters.isNotEmpty)
          ? queryParameters
          : null,
    );
  }

  Uri get _wsUri {
    final wsScheme = _httpBase.scheme == 'https' ? 'wss' : 'ws';
    return _httpBase.replace(
      scheme: wsScheme,
      path: '$_basePath/ws/telemetry',
      query: null,
      fragment: null,
    );
  }

  Future<bool> testConnection() async {
    try {
      final res = await http
          .get(_buildHttpUri('/api/status'))
          .timeout(const Duration(seconds: 3));
      return res.statusCode == 200;
    } catch (_) {
      return false;
    }
  }

  void connectTelemetry() {
    unawaited(_connectWs());
  }

  Future<void> _connectWs() async {
    if (_disposed) return;
    final gen = ++_wsGen;
    _reconnectTimer?.cancel();
    try {
      await _channel?.sink.close();
    } catch (_) {}
    _channel = null;

    try {
      final channel = WebSocketChannel.connect(_wsUri);
      _channel = channel;
      await channel.ready;
      if (_disposed || gen != _wsGen) {
        try {
          await channel.sink.close();
        } catch (_) {}
        return;
      }
      if (!_connController.isClosed) {
        _connController.add(true);
      }
      channel.stream.listen(
        (data) {
          if (_disposed || gen != _wsGen) return;
          try {
            final json = jsonDecode(data as String) as Map<String, dynamic>;
            if (!_telemetryController.isClosed) {
              _telemetryController.add(Telemetry.fromJson(json));
            }
          } catch (_) {}
        },
        onError: (_) {
          if (_disposed || gen != _wsGen) return;
          if (!_connController.isClosed) _connController.add(false);
          _scheduleReconnect();
        },
        onDone: () {
          if (_disposed || gen != _wsGen) return;
          if (!_connController.isClosed) _connController.add(false);
          _scheduleReconnect();
        },
      );
    } catch (_) {
      if (_disposed || gen != _wsGen) return;
      if (!_connController.isClosed) _connController.add(false);
      _scheduleReconnect();
    }
  }

  void _scheduleReconnect() {
    if (_disposed) return;
    _reconnectTimer?.cancel();
    _reconnectTimer = Timer(const Duration(seconds: 2), () {
      unawaited(_connectWs());
    });
  }

  void disconnectTelemetry() {
    _wsGen++;
    _reconnectTimer?.cancel();
    _reconnectTimer = null;
    try {
      _channel?.sink.close();
    } catch (_) {}
    _channel = null;
  }

  // ---- REST helpers ----

  Future<ApiResult> _postJson(String path, [Map<String, dynamic>? body]) async {
    try {
      final res = await http
          .post(
            _buildHttpUri(path),
            headers: body != null ? {'Content-Type': 'application/json'} : null,
            body: body != null ? jsonEncode(body) : null,
          )
          .timeout(const Duration(seconds: 5));

      Map<String, dynamic>? parsed;
      try {
        final decoded = jsonDecode(res.body);
        if (decoded is Map<String, dynamic>) {
          parsed = decoded;
        }
      } catch (_) {}

      final isHttpOk = res.statusCode >= 200 && res.statusCode < 300;
      final bodyOk = (parsed != null && parsed.containsKey('ok'))
          ? parsed['ok'] == true
          : isHttpOk;
      final ok = isHttpOk && bodyOk;
      final errorMsg = ok
          ? null
          : (parsed?['error'] as String?) ??
              parsed?['detail']?.toString() ??
              'HTTP ${res.statusCode}';

      return ApiResult(
        ok: ok,
        error: errorMsg,
        statusCode: res.statusCode,
        data: parsed,
      );
    } catch (e) {
      return ApiResult(ok: false, error: e.toString());
    }
  }

  Future<ApiResult> sendCmdVel(double linear, double angular) =>
      _postJson('/api/cmd_vel', {'linear': linear, 'angular': angular});

  Future<ApiResult> sendGoal(double x, double y, {double yaw = 0}) =>
      _postJson('/api/goal', {'x': x, 'y': y, 'yaw': yaw});

  Future<ApiResult> sendStop() => _postJson('/api/stop');

  Future<ApiResult> clearEstop() => _postJson('/api/estop/clear');

  Future<ApiResult> sendInitialPose(double x, double y, double theta) =>
      _postJson('/api/initial_pose', {'x': x, 'y': y, 'theta': theta});

  Future<ApiResult> sendGoalSequence(List<String> nodes) =>
      _postJson('/api/goal_sequence', {'nodes': nodes});

  Future<MapMetadata?> fetchMapMetadata({String? mapName}) async {
    try {
      final q = (mapName != null && mapName.isNotEmpty)
          ? {'map_name': mapName}
          : null;
      final res = await http
          .get(_buildHttpUri('/api/map/metadata', q))
          .timeout(const Duration(seconds: 5));
      if (res.statusCode != 200) return null;
      final j = jsonDecode(res.body) as Map<String, dynamic>;
      return MapMetadata.fromJson(j);
    } catch (_) {
      return null;
    }
  }

  Future<String?> getMapImageB64({String? mapName}) async {
    try {
      final q = (mapName != null && mapName.isNotEmpty)
          ? {'map_name': mapName}
          : null;
      final res = await http
          .get(_buildHttpUri('/api/map', q))
          .timeout(const Duration(seconds: 5));
      if (res.statusCode != 200) return null;
      final j = jsonDecode(res.body) as Map<String, dynamic>;
      return j['image'] as String?;
    } catch (_) {
      return null;
    }
  }

  void dispose() {
    _disposed = true;
    disconnectTelemetry();
    _telemetryController.close();
    _connController.close();
  }
}
