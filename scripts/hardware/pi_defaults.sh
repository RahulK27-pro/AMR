#!/usr/bin/env bash
# Shared default Pi target IP and local CycloneDDS configuration helper.

AMR_DEFAULT_PI_IP="${AMR_DEFAULT_PI_IP:-100.94.180.64}"

amr_is_local_ip() {
    case "${1:-}" in
        ""|"127.0.0.1"|"localhost"|"::1"|"local"|"pi") return 0 ;;
        *) return 1 ;;
    esac
}

amr_write_local_cyclonedds_xml() {
    local target_xml="${1:-/tmp/cyclonedds_local_pi.xml}"
    local tmp_xml="${target_xml}.tmp.$$"
    mkdir -p "$(dirname "$target_xml")"
    cat <<'EOF' > "$tmp_xml"
<?xml version="1.0" encoding="UTF-8" ?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain Id="7">
    <General>
      <Interfaces>
        <NetworkInterface address="127.0.0.1"/>
      </Interfaces>
      <AllowMulticast>false</AllowMulticast>
    </General>
    <Internal>
      <SocketReceiveBufferSize max="10MB"/>
    </Internal>
    <Discovery>
      <Peers>
        <Peer Address="127.0.0.1"/>
      </Peers>
    </Discovery>
  </Domain>
</CycloneDDS>
EOF
    mv -f "$tmp_xml" "$target_xml"
}
