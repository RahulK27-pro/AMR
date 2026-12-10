import 'dart:async';
import 'dart:convert';
import 'dart:math' as math;
import 'dart:typed_data';
import 'package:flutter/material.dart';
import '../services/amr_bridge_service.dart';

/// MapScreen — shows the active map overlaid with live robot pose
/// (handled server-side, fetched every 2 s from /api/map) and calibrated
/// using dynamic metadata from /api/map/metadata.
/// Tap anywhere on the rendered map image to send a navigation goal.
class MapScreen extends StatefulWidget {
  final AmrBridgeService service;
  final Telemetry? telemetry;

  const MapScreen({super.key, required this.service, this.telemetry});

  @override
  State<MapScreen> createState() => _MapScreenState();
}

class _MapScreenState extends State<MapScreen> {
  Uint8List? _mapBytes;
  MapMetadata? _mapMeta;
  String? _loadedMapName;
  Timer? _fetchTimer;
  bool _loading = true;
  String? _feedback;
  bool _feedbackError = false;
  Timer? _feedbackTimer;

  // Initial pose mode
  bool _initialPoseMode = false;
  final _initXCtrl = TextEditingController();
  final _initYCtrl = TextEditingController();
  final _initThCtrl = TextEditingController(text: '0');

  @override
  void initState() {
    super.initState();
    _loadedMapName = widget.telemetry?.activeMap;
    _fetchMapMetadata(mapName: _loadedMapName);
    _fetchMap();
    _fetchTimer = Timer.periodic(const Duration(seconds: 2), (_) => _fetchMap());
  }

  @override
  void didUpdateWidget(covariant MapScreen oldWidget) {
    super.didUpdateWidget(oldWidget);
    final nextMap = widget.telemetry?.activeMap;
    if (nextMap != null && nextMap.isNotEmpty && nextMap != _loadedMapName) {
      _loadedMapName = nextMap;
      _fetchMapMetadata(mapName: nextMap);
      _fetchMap();
    }
  }

  @override
  void dispose() {
    _fetchTimer?.cancel();
    _feedbackTimer?.cancel();
    _initXCtrl.dispose();
    _initYCtrl.dispose();
    _initThCtrl.dispose();
    super.dispose();
  }

  Future<void> _fetchMapMetadata({String? mapName}) async {
    final meta = await widget.service.fetchMapMetadata(mapName: mapName);
    if (meta != null && mounted) {
      setState(() {
        _mapMeta = meta;
      });
    }
  }

  Future<void> _fetchMap() async {
    final activeMap = widget.telemetry?.activeMap;
    if (_mapMeta == null) {
      unawaited(_fetchMapMetadata(mapName: activeMap));
    }
    final b64 = await widget.service.getMapImageB64(mapName: activeMap);
    if (b64 == null || !mounted) return;
    try {
      final bytes = base64Decode(b64);
      setState(() {
        _mapBytes = bytes;
        _loading = false;
      });
    } catch (_) {}
  }

  void _showFeedback(String msg, {bool isError = false}) {
    setState(() {
      _feedback = msg;
      _feedbackError = isError;
    });
    _feedbackTimer?.cancel();
    _feedbackTimer = Timer(const Duration(seconds: 3), () {
      if (mounted) {
        setState(() {
          _feedback = null;
          _feedbackError = false;
        });
      }
    });
  }

  Future<void> _onTap(BuildContext context, TapDownDetails details, Size containerSize) async {
    final meta = _mapMeta;
    if (meta == null || meta.width <= 0 || meta.height <= 0) {
      _showFeedback('Map metadata not loaded yet — waiting for /api/map/metadata', isError: true);
      return;
    }

    final mapW = meta.width.toDouble();
    final mapH = meta.height.toDouble();
    final scale = math.min(containerSize.width / mapW, containerSize.height / mapH);
    if (scale <= 0) return;

    final renderedW = mapW * scale;
    final renderedH = mapH * scale;
    final offsetX = (containerSize.width - renderedW) / 2.0;
    final offsetY = (containerSize.height - renderedH) / 2.0;

    final localX = details.localPosition.dx - offsetX;
    final localY = details.localPosition.dy - offsetY;
    if (localX < 0 || localX > renderedW || localY < 0 || localY > renderedH) {
      return;
    }

    final col = (localX / renderedW) * mapW;
    final row = (localY / renderedH) * mapH;
    final wx = col * meta.resolution + meta.originX;
    final wy = (mapH - row) * meta.resolution + meta.originY;

    if (_initialPoseMode) {
      _initXCtrl.text = wx.toStringAsFixed(2);
      _initYCtrl.text = wy.toStringAsFixed(2);
      return;
    }

    _showFeedback('Sending goal (${wx.toStringAsFixed(2)}, ${wy.toStringAsFixed(2)})…');
    final res = await widget.service.sendGoal(wx, wy);
    if (!mounted) return;
    if (res.ok) {
      _showFeedback('Goal sent → (${wx.toStringAsFixed(2)}, ${wy.toStringAsFixed(2)})');
    } else {
      _showFeedback(res.error ?? 'Failed to send goal', isError: true);
    }
  }

  @override
  Widget build(BuildContext context) {
    final t = widget.telemetry;
    final navState = t?.navState ?? 'IDLE';

    return Column(
      children: [
        // Toolbar
        Padding(
          padding: const EdgeInsets.symmetric(horizontal: 12, vertical: 6),
          child: Row(children: [
            _NavStateBadge(state: navState),
            const Spacer(),
            if (t != null)
              Text(
                '(${t.x.toStringAsFixed(2)}, ${t.y.toStringAsFixed(2)}) m',
                style: const TextStyle(fontFamily: 'monospace', fontSize: 12, color: Colors.cyan),
              ),
            const SizedBox(width: 8),
            TextButton.icon(
              icon: Icon(_initialPoseMode ? Icons.check : Icons.my_location_outlined, size: 16),
              label: Text(_initialPoseMode ? 'Cancel' : 'Set Pose'),
              style: TextButton.styleFrom(
                foregroundColor: _initialPoseMode ? Colors.amberAccent : Colors.blue,
              ),
              onPressed: () => setState(() => _initialPoseMode = !_initialPoseMode),
            ),
          ]),
        ),

        // Initial pose form
        if (_initialPoseMode)
          Card(
            margin: const EdgeInsets.symmetric(horizontal: 12),
            child: Padding(
              padding: const EdgeInsets.all(12),
              child: Column(
                crossAxisAlignment: CrossAxisAlignment.start,
                children: [
                  const Text('Set AMCL Initial Pose', style: TextStyle(fontWeight: FontWeight.bold, fontSize: 13)),
                  const SizedBox(height: 8),
                  Row(children: [
                    Expanded(
                      child: TextField(
                        controller: _initXCtrl,
                        decoration: const InputDecoration(labelText: 'X (m)', isDense: true, border: OutlineInputBorder()),
                        keyboardType: const TextInputType.numberWithOptions(signed: true, decimal: true),
                      ),
                    ),
                    const SizedBox(width: 8),
                    Expanded(
                      child: TextField(
                        controller: _initYCtrl,
                        decoration: const InputDecoration(labelText: 'Y (m)', isDense: true, border: OutlineInputBorder()),
                        keyboardType: const TextInputType.numberWithOptions(signed: true, decimal: true),
                      ),
                    ),
                    const SizedBox(width: 8),
                    Expanded(
                      child: TextField(
                        controller: _initThCtrl,
                        decoration: const InputDecoration(labelText: 'θ (°)', isDense: true, border: OutlineInputBorder()),
                        keyboardType: const TextInputType.numberWithOptions(signed: true, decimal: true),
                      ),
                    ),
                  ]),
                  const SizedBox(height: 8),
                  SizedBox(
                    width: double.infinity,
                    child: FilledButton(
                      onPressed: () async {
                        final x = double.tryParse(_initXCtrl.text) ?? 0;
                        final y = double.tryParse(_initYCtrl.text) ?? 0;
                        final th = (double.tryParse(_initThCtrl.text) ?? 0) * math.pi / 180.0;
                        final res = await widget.service.sendInitialPose(x, y, th);
                        if (!mounted) return;
                        if (res.ok) {
                          setState(() => _initialPoseMode = false);
                          _showFeedback('Initial pose set at ($x, $y)');
                        } else {
                          _showFeedback(res.error ?? 'Failed to set initial pose', isError: true);
                        }
                      },
                      child: const Text('Apply Initial Pose'),
                    ),
                  ),
                ],
              ),
            ),
          ),

        // Map
        Expanded(
          child: Padding(
            padding: const EdgeInsets.all(8),
            child: ClipRRect(
              borderRadius: BorderRadius.circular(12),
              child: _loading
                  ? const Center(
                      child: Column(mainAxisSize: MainAxisSize.min, children: [
                        CircularProgressIndicator(),
                        SizedBox(height: 16),
                        Text('Loading map…', style: TextStyle(color: Colors.grey)),
                      ]),
                    )
                  : _mapBytes == null
                      ? const Center(child: Text('Map not available.\nIs bridge_server.py running?', textAlign: TextAlign.center))
                      : LayoutBuilder(builder: (ctx, constraints) {
                          final containerSize = Size(constraints.maxWidth, constraints.maxHeight);
                          return GestureDetector(
                            onTapDown: (d) => _onTap(ctx, d, containerSize),
                            child: Stack(
                              children: [
                                Image.memory(
                                  _mapBytes!,
                                  fit: BoxFit.contain,
                                  width: double.infinity,
                                  height: double.infinity,
                                ),
                                // Feedback toast
                                if (_feedback != null)
                                  Positioned(
                                    top: 8,
                                    left: 8,
                                    right: 8,
                                    child: Material(
                                      color: _feedbackError ? Colors.red.shade900.withValues(alpha: 0.92) : Colors.black87,
                                      borderRadius: BorderRadius.circular(8),
                                      child: Padding(
                                        padding: const EdgeInsets.symmetric(horizontal: 12, vertical: 8),
                                        child: Text(
                                          _feedback!,
                                          style: TextStyle(
                                            color: _feedbackError ? Colors.white : Colors.cyanAccent,
                                            fontFamily: 'monospace',
                                            fontSize: 12,
                                          ),
                                        ),
                                      ),
                                    ),
                                  ),
                                // Tap hint
                                Positioned(
                                  bottom: 8,
                                  right: 8,
                                  child: Container(
                                    padding: const EdgeInsets.symmetric(horizontal: 8, vertical: 4),
                                    decoration: BoxDecoration(
                                      color: Colors.black54,
                                      borderRadius: BorderRadius.circular(6),
                                    ),
                                    child: const Text('Tap to navigate', style: TextStyle(fontSize: 11, color: Colors.white54)),
                                  ),
                                ),
                              ],
                            ),
                          );
                        }),
            ),
          ),
        ),
      ],
    );
  }
}

Color navStateColor(String? state) {
  switch (state) {
    case 'NAVIGATING':
      return Colors.greenAccent;
    case 'PLANNING':
      return Colors.blueAccent;
    case 'ARRIVED':
      return Colors.amberAccent;
    case 'YIELDING':
      return Colors.orangeAccent;
    case 'DETOURING':
    case 'RE_ROUTING':
      return Colors.lightBlueAccent;
    case 'RECOVERY':
    case 'RECOVERING':
      return Colors.deepOrangeAccent;
    case 'PREEMPTED':
      return Colors.purpleAccent;
    case 'ESTOP':
    case 'MOTOR_STALL':
    case 'OBSTACLE_BLOCKED':
    case 'WHEEL_SLIP':
    case 'MAP_MISMATCH':
      return Colors.redAccent;
    default:
      return Colors.grey;
  }
}

class _NavStateBadge extends StatelessWidget {
  final String state;
  const _NavStateBadge({required this.state});

  @override
  Widget build(BuildContext context) {
    final color = navStateColor(state);
    return Container(
      padding: const EdgeInsets.symmetric(horizontal: 10, vertical: 4),
      decoration: BoxDecoration(
        color: color.withValues(alpha: 0.1),
        border: Border.all(color: color, width: 1),
        borderRadius: BorderRadius.circular(20),
      ),
      child: Row(mainAxisSize: MainAxisSize.min, children: [
        Container(width: 6, height: 6, decoration: BoxDecoration(color: color, shape: BoxShape.circle)),
        const SizedBox(width: 6),
        Text(state, style: TextStyle(fontSize: 12, fontWeight: FontWeight.w700, color: color, letterSpacing: 0.5)),
      ]),
    );
  }
}
