import 'dart:async';
import 'package:flutter/material.dart';
import '../services/amr_bridge_service.dart';

/// ControlTab — D-pad teleop, E-STOP & safety fault clear, speed slider,
/// manual goal / initial pose, and goal sequence runner.
class ControlTab extends StatefulWidget {
  final AmrBridgeService service;
  final Telemetry? telemetry;

  const ControlTab({super.key, required this.service, this.telemetry});

  @override
  State<ControlTab> createState() => _ControlTabState();
}

class _ControlTabState extends State<ControlTab> {
  static const _faultStates = {
    'ESTOP',
    'MOTOR_STALL',
    'OBSTACLE_BLOCKED',
    'WHEEL_SLIP',
    'MAP_MISMATCH',
  };

  double _speedFactor = 0.5;
  Timer? _cmdTimer;
  double _joyLinear = 0, _joyAngular = 0;
  String? _actionError;

  // Goal form
  final _goalXCtrl = TextEditingController();
  final _goalYCtrl = TextEditingController();

  // Sequence form
  final _seqCtrl = TextEditingController();

  double get _vMax {
    final lim = widget.telemetry?.limits;
    if (lim != null && lim.maxLinear > 0) return lim.maxLinear;
    return widget.telemetry?.mode == 'sim' ? 0.80 : 0.45;
  }

  double get _wMax {
    final lim = widget.telemetry?.limits;
    if (lim != null && lim.maxAngular > 0) return lim.maxAngular;
    return widget.telemetry?.mode == 'sim' ? 1.80 : 2.00;
  }

  bool get _faultOrEstopActive {
    final t = widget.telemetry;
    if (t == null) return false;
    return t.estopActive ||
        _faultStates.contains(t.navState) ||
        t.motorFault != null;
  }

  String get _faultBannerTitle {
    final t = widget.telemetry;
    if (t == null) return '⛔ E-STOP ACTIVE';
    if (t.estopActive || t.navState == 'ESTOP') return '⛔ E-STOP ACTIVE';
    if (t.motorFault != null) {
      final fault = t.motorFault!['fault'] ?? 'MOTOR_STALL';
      final side = t.motorFault!['side'];
      return side != null ? '⛔ FAULT: $fault ($side)' : '⛔ FAULT: $fault';
    }
    return '⛔ SAFETY HALT: ${t.navState}';
  }

  @override
  void initState() {
    super.initState();
    // Send cmd_vel at 10 Hz while a D-pad button is held
    _cmdTimer = Timer.periodic(const Duration(milliseconds: 100), (_) async {
      if (_joyLinear != 0 || _joyAngular != 0) {
        final res = await widget.service.sendCmdVel(_joyLinear, _joyAngular);
        if (!mounted) return;
        if (!res.ok) {
          setState(() {
            _joyLinear = 0;
            _joyAngular = 0;
            _actionError = res.error ?? 'Drive command rejected';
          });
        }
      }
    });
  }

  @override
  void dispose() {
    _cmdTimer?.cancel();
    _goalXCtrl.dispose();
    _goalYCtrl.dispose();
    _seqCtrl.dispose();
    super.dispose();
  }

  void _startMove(double linear, double angular) {
    setState(() {
      _actionError = null;
      _joyLinear = linear * _speedFactor;
      _joyAngular = angular * _speedFactor;
    });
    unawaited(widget.service.sendCmdVel(_joyLinear, _joyAngular));
  }

  void _stopMove() {
    if (_joyLinear == 0 && _joyAngular == 0) return;
    setState(() {
      _joyLinear = 0;
      _joyAngular = 0;
    });
    unawaited(widget.service.sendCmdVel(0, 0));
  }

  void _handleApiResult(ApiResult res, String successMsg) {
    if (!mounted) return;
    if (res.ok) {
      setState(() => _actionError = null);
      ScaffoldMessenger.of(context).showSnackBar(
        SnackBar(content: Text(successMsg), duration: const Duration(seconds: 2)),
      );
    } else {
      setState(() => _actionError = res.error ?? 'Bridge request failed');
    }
  }

  Widget _dpadBtn(IconData icon, double lin, double ang, {double size = 56}) {
    return Listener(
      behavior: HitTestBehavior.opaque,
      onPointerDown: (_) => _startMove(lin, ang),
      onPointerUp: (_) => _stopMove(),
      onPointerCancel: (_) => _stopMove(),
      child: GestureDetector(
        behavior: HitTestBehavior.opaque,
        // Claim pan gestures so SingleChildScrollView / TabBarView cannot steal held D-pad presses.
        onPanStart: (_) {},
        onPanEnd: (_) => _stopMove(),
        onPanCancel: () => _stopMove(),
        child: Container(
          width: size,
          height: size,
          decoration: BoxDecoration(
            color: Theme.of(context).colorScheme.surfaceContainerHighest,
            borderRadius: BorderRadius.circular(12),
            border: Border.all(color: Colors.white24),
          ),
          child: Icon(icon, size: 24),
        ),
      ),
    );
  }

  @override
  Widget build(BuildContext context) {
    return SingleChildScrollView(
      padding: const EdgeInsets.all(16),
      child: Column(
        children: [
          // ── Error banner (HTTP 409 / bridge rejection) ──────────────────
          if (_actionError != null)
            Container(
              width: double.infinity,
              margin: const EdgeInsets.only(bottom: 12),
              padding: const EdgeInsets.symmetric(horizontal: 12, vertical: 10),
              decoration: BoxDecoration(
                color: Colors.red.withValues(alpha: 0.15),
                border: Border.all(color: Colors.redAccent),
                borderRadius: BorderRadius.circular(8),
              ),
              child: Row(
                children: [
                  const Icon(Icons.error_outline, color: Colors.redAccent, size: 18),
                  const SizedBox(width: 8),
                  Expanded(
                    child: Text(
                      _actionError!,
                      style: const TextStyle(color: Colors.redAccent, fontSize: 13),
                    ),
                  ),
                  IconButton(
                    icon: const Icon(Icons.close, size: 16, color: Colors.redAccent),
                    padding: EdgeInsets.zero,
                    constraints: const BoxConstraints(),
                    onPressed: () => setState(() => _actionError = null),
                  ),
                ],
              ),
            ),

          // ── E-STOP / Fault Latch ────────────────────────────────────────
          if (_faultOrEstopActive)
            _EstopActive(
              title: _faultBannerTitle,
              onClear: () async {
                final res = await widget.service.clearEstop();
                _handleApiResult(res, 'E-Stop / fault cleared');
              },
            )
          else
            SizedBox(
              width: double.infinity,
              height: 56,
              child: ElevatedButton.icon(
                style: ElevatedButton.styleFrom(
                  backgroundColor: Colors.redAccent,
                  foregroundColor: Colors.white,
                  shape: RoundedRectangleBorder(borderRadius: BorderRadius.circular(10)),
                ),
                icon: const Icon(Icons.stop_circle_outlined),
                label: const Text('EMERGENCY STOP', style: TextStyle(fontWeight: FontWeight.w800, letterSpacing: 1)),
                onPressed: () async {
                  final res = await widget.service.sendStop();
                  if (!mounted) return;
                  if (!res.ok) {
                    setState(() => _actionError = res.error ?? 'Failed to send E-STOP');
                  }
                },
              ),
            ),

          const SizedBox(height: 20),

          // ── D-pad ────────────────────────────────────────────────────────
          Card(
            shape: RoundedRectangleBorder(borderRadius: BorderRadius.circular(12)),
            child: Padding(
              padding: const EdgeInsets.all(16),
              child: Column(children: [
                Text(
                  'Teleop (max ${_vMax.toStringAsFixed(2)} m/s, ${_wMax.toStringAsFixed(2)} rad/s)',
                  style: Theme.of(context).textTheme.labelLarge?.copyWith(color: Colors.white54),
                ),
                const SizedBox(height: 12),
                // Speed slider
                Row(children: [
                  const Icon(Icons.slow_motion_video_outlined, size: 16, color: Colors.white38),
                  Expanded(
                    child: Slider(
                      value: _speedFactor,
                      min: 0.1,
                      max: 1.0,
                      divisions: 9,
                      label: '${(_speedFactor * 100).round()}%',
                      onChanged: (v) => setState(() => _speedFactor = v),
                    ),
                  ),
                  const Icon(Icons.fast_forward_outlined, size: 16, color: Colors.white38),
                ]),
                const SizedBox(height: 8),
                // Up
                Row(mainAxisAlignment: MainAxisAlignment.center, children: [
                  _dpadBtn(Icons.keyboard_arrow_up, _vMax, 0),
                ]),
                const SizedBox(height: 4),
                // Left | Stop | Right
                Row(mainAxisAlignment: MainAxisAlignment.center, children: [
                  _dpadBtn(Icons.keyboard_arrow_left, 0, _wMax),
                  const SizedBox(width: 4),
                  GestureDetector(
                    onTap: () {
                      _stopMove();
                      unawaited(widget.service.sendCmdVel(0, 0));
                    },
                    child: Container(
                      width: 56,
                      height: 56,
                      decoration: BoxDecoration(
                        color: Colors.red.withValues(alpha: 0.2),
                        borderRadius: BorderRadius.circular(12),
                        border: Border.all(color: Colors.redAccent.withValues(alpha: 0.5)),
                      ),
                      child: const Icon(Icons.stop, color: Colors.redAccent),
                    ),
                  ),
                  const SizedBox(width: 4),
                  _dpadBtn(Icons.keyboard_arrow_right, 0, -_wMax),
                ]),
                const SizedBox(height: 4),
                // Down
                Row(mainAxisAlignment: MainAxisAlignment.center, children: [
                  _dpadBtn(Icons.keyboard_arrow_down, -_vMax, 0),
                ]),
              ]),
            ),
          ),

          const SizedBox(height: 16),

          // ── Manual goal ──────────────────────────────────────────────────
          Card(
            shape: RoundedRectangleBorder(borderRadius: BorderRadius.circular(12)),
            child: Padding(
              padding: const EdgeInsets.all(16),
              child: Column(
                crossAxisAlignment: CrossAxisAlignment.start,
                children: [
                  Row(children: [
                    const Icon(Icons.navigation_outlined, size: 16, color: Colors.white54),
                    const SizedBox(width: 6),
                    Text('Send Goal', style: Theme.of(context).textTheme.labelLarge?.copyWith(color: Colors.white54)),
                  ]),
                  const SizedBox(height: 12),
                  Row(children: [
                    Expanded(
                      child: TextField(
                        controller: _goalXCtrl,
                        decoration: const InputDecoration(labelText: 'X (m)', isDense: true, border: OutlineInputBorder()),
                        keyboardType: const TextInputType.numberWithOptions(decimal: true, signed: true),
                      ),
                    ),
                    const SizedBox(width: 8),
                    Expanded(
                      child: TextField(
                        controller: _goalYCtrl,
                        decoration: const InputDecoration(labelText: 'Y (m)', isDense: true, border: OutlineInputBorder()),
                        keyboardType: const TextInputType.numberWithOptions(decimal: true, signed: true),
                      ),
                    ),
                  ]),
                  const SizedBox(height: 10),
                  Row(children: [
                    Expanded(
                      child: FilledButton.icon(
                        icon: const Icon(Icons.play_arrow, size: 18),
                        label: const Text('Navigate'),
                        onPressed: () async {
                          final x = double.tryParse(_goalXCtrl.text);
                          final y = double.tryParse(_goalYCtrl.text);
                          if (x == null || y == null) return;
                          final res = await widget.service.sendGoal(x, y);
                          _handleApiResult(res, 'Goal sent → ($x, $y)');
                        },
                      ),
                    ),
                    const SizedBox(width: 8),
                    OutlinedButton.icon(
                      icon: const Icon(Icons.my_location, size: 16),
                      label: const Text('Init Pose'),
                      onPressed: () async {
                        final x = double.tryParse(_goalXCtrl.text) ?? 0;
                        final y = double.tryParse(_goalYCtrl.text) ?? 0;
                        final res = await widget.service.sendInitialPose(x, y, 0);
                        _handleApiResult(res, 'Initial pose set at ($x, $y)');
                      },
                    ),
                  ]),
                ],
              ),
            ),
          ),

          const SizedBox(height: 16),

          // ── Goal Sequence ─────────────────────────────────────────────────
          Card(
            shape: RoundedRectangleBorder(borderRadius: BorderRadius.circular(12)),
            child: Padding(
              padding: const EdgeInsets.all(16),
              child: Column(
                crossAxisAlignment: CrossAxisAlignment.start,
                children: [
                  Row(children: [
                    const Icon(Icons.checklist_rtl_outlined, size: 16, color: Colors.white54),
                    const SizedBox(width: 6),
                    Text('Goal Sequence', style: Theme.of(context).textTheme.labelLarge?.copyWith(color: Colors.white54)),
                  ]),
                  const SizedBox(height: 12),
                  TextField(
                    controller: _seqCtrl,
                    decoration: const InputDecoration(
                      labelText: 'Node IDs (e.g. N5, N12, N40)',
                      isDense: true,
                      border: OutlineInputBorder(),
                    ),
                  ),
                  const SizedBox(height: 10),
                  SizedBox(
                    width: double.infinity,
                    child: FilledButton.tonal(
                      child: const Text('Run Sequence'),
                      onPressed: () async {
                        final nodes = _seqCtrl.text
                            .split(',')
                            .map((s) => s.trim())
                            .where((s) => s.isNotEmpty)
                            .toList();
                        if (nodes.isEmpty) return;
                        final res = await widget.service.sendGoalSequence(nodes);
                        _handleApiResult(res, 'Sequence sent: ${nodes.join(" → ")}');
                      },
                    ),
                  ),
                ],
              ),
            ),
          ),
        ],
      ),
    );
  }
}

class _EstopActive extends StatelessWidget {
  final String title;
  final VoidCallback onClear;
  const _EstopActive({required this.title, required this.onClear});

  @override
  Widget build(BuildContext context) => Container(
        width: double.infinity,
        padding: const EdgeInsets.all(16),
        decoration: BoxDecoration(
          color: Colors.red.withValues(alpha: 0.1),
          border: Border.all(color: Colors.redAccent),
          borderRadius: BorderRadius.circular(10),
        ),
        child: Column(children: [
          Text(
            title,
            textAlign: TextAlign.center,
            style: const TextStyle(color: Colors.redAccent, fontWeight: FontWeight.w800, fontSize: 16, letterSpacing: 1),
          ),
          const SizedBox(height: 10),
          SizedBox(
            width: double.infinity,
            child: OutlinedButton(
              onPressed: onClear,
              style: OutlinedButton.styleFrom(foregroundColor: Colors.greenAccent),
              child: const Text('✓ Clear E-Stop & Resume'),
            ),
          ),
        ]),
      );
}
