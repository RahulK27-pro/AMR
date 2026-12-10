import 'dart:async';
import 'package:flutter/material.dart';
import '../services/amr_bridge_service.dart';
import 'control_tab.dart';
import 'monitor_tab.dart';
import 'map_screen.dart';

class HomeScreen extends StatefulWidget {
  final AmrBridgeService service;
  const HomeScreen({super.key, required this.service});

  @override
  State<HomeScreen> createState() => _HomeScreenState();
}

class _HomeScreenState extends State<HomeScreen> {
  Telemetry? _latestTelemetry;
  bool _connected = false;
  StreamSubscription<Telemetry>? _telSub;
  StreamSubscription<bool>? _connSub;

  @override
  void initState() {
    super.initState();
    widget.service.connectTelemetry();
    _telSub = widget.service.telemetryStream.listen((t) {
      if (mounted) setState(() => _latestTelemetry = t);
    });
    _connSub = widget.service.connectionStream.listen((c) {
      if (mounted) setState(() => _connected = c);
    });
  }

  @override
  void dispose() {
    _telSub?.cancel();
    _connSub?.cancel();
    widget.service.dispose();
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    final navState = _latestTelemetry?.navState ?? 'IDLE';
    final stateColor = navStateColor(navState);

    return DefaultTabController(
      length: 3,
      child: Scaffold(
        appBar: AppBar(
          title: Row(children: [
            const Text('AMR Control'),
            const SizedBox(width: 12),
            // Nav state badge
            Container(
              padding: const EdgeInsets.symmetric(horizontal: 8, vertical: 3),
              decoration: BoxDecoration(
                color: stateColor.withValues(alpha: 0.15),
                border: Border.all(color: stateColor, width: 1),
                borderRadius: BorderRadius.circular(12),
              ),
              child: Text(
                navState,
                style: TextStyle(
                  fontSize: 11,
                  fontWeight: FontWeight.w700,
                  color: stateColor,
                  letterSpacing: 0.8,
                ),
              ),
            ),
          ]),
          actions: [
            // Connection indicator
            Padding(
              padding: const EdgeInsets.only(right: 8),
              child: Icon(
                Icons.circle,
                size: 10,
                color: _connected ? Colors.greenAccent : Colors.redAccent,
              ),
            ),
            // E-STOP action button
            IconButton(
              icon: const Icon(Icons.stop_circle_outlined, color: Colors.redAccent),
              tooltip: 'Emergency Stop',
              onPressed: () async {
                final messenger = ScaffoldMessenger.of(context);
                final res = await widget.service.sendStop();
                if (!mounted) return;
                messenger.showSnackBar(
                  SnackBar(
                    content: Text(res.ok ? '⛔ E-STOP sent!' : (res.error ?? 'Failed to send E-STOP')),
                    backgroundColor: Colors.redAccent,
                    duration: const Duration(seconds: 2),
                  ),
                );
              },
            ),
          ],
          bottom: const TabBar(tabs: [
            Tab(icon: Icon(Icons.map_outlined), text: 'Map'),
            Tab(icon: Icon(Icons.gamepad_outlined), text: 'Control'),
            Tab(icon: Icon(Icons.monitor_heart_outlined), text: 'Monitor'),
          ]),
        ),
        body: TabBarView(
          children: [
            MapScreen(service: widget.service, telemetry: _latestTelemetry),
            ControlTab(service: widget.service, telemetry: _latestTelemetry),
            MonitorTab(service: widget.service, telemetry: _latestTelemetry),
          ],
        ),
      ),
    );
  }
}
