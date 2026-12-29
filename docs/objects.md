# AxisForge CoE

[主站配置与工程说明](../README.md)

首发、最近快照仍用 2400h、2420h。历史码查询 1003h。

SDO access. P = PRE-OP write, R = read, RP = read and PRE-OP write. Parameter IDs are decimal. All indices are hex.

|Index|Type|Access|Object / unit|
|---|---|---|---|
|1000|UDINT|R|Device type|
|1001|USINT|R|Error register|
|1003:0|USINT|RP|Pre-defined error field / Count|
|1003:1|UDINT|R|Pre-defined error field / History 1|
|1003:2|UDINT|R|Pre-defined error field / History 2|
|1003:3|UDINT|R|Pre-defined error field / History 3|
|1003:4|UDINT|R|Pre-defined error field / History 4|
|1008|STRING(9)|R|Device name|
|1009|STRING(5)|R|Hardware version|
|100A|STRING(5)|R|Software version|
|1010:0|USINT|R|Store parameters / Count|
|1010:1|UDINT|RP|Store parameters / Save active parameters|
|1011:0|USINT|R|Restore default parameters / Count|
|1011:1|UDINT|RP|Restore default parameters / Load defaults into draft|
|1018:0|USINT|ro|Identity / SubIndex 000|
|1018:1|UDINT|ro|Identity / Vendor ID|
|1018:2|UDINT|ro|Identity / Product code|
|1018:3|UDINT|ro|Identity / Revision|
|1018:4|UDINT|ro|Identity / Serial number|
|10F1:0|USINT|ro|Error Settings / SubIndex 000|
|10F1:1|UDINT|rw|Error Settings / Local Error Reaction|
|10F1:2|UINT|rw|Error Settings / Sync Error Counter Limit|
|1600:0|USINT|R|RxPDO standard / Count|
|1600:1|UDINT|R|RxPDO standard / Mapping 1|
|1600:2|UDINT|R|RxPDO standard / Mapping 2|
|1600:3|UDINT|R|RxPDO standard / Mapping 3|
|1600:4|UDINT|R|RxPDO standard / Mapping 4|
|1600:5|UDINT|R|RxPDO standard / Mapping 5|
|1600:6|UDINT|R|RxPDO standard / Mapping 6|
|1600:7|UDINT|R|RxPDO standard / Mapping 7|
|1600:8|UDINT|R|RxPDO standard / Mapping 8|
|1600:9|UDINT|R|RxPDO standard / Mapping 9|
|1601:0|USINT|R|RxPDO CSP / Count|
|1601:1|UDINT|R|RxPDO CSP / Mapping 1|
|1601:2|UDINT|R|RxPDO CSP / Mapping 2|
|1602:0|USINT|R|RxPDO CSV / Count|
|1602:1|UDINT|R|RxPDO CSV / Mapping 1|
|1602:2|UDINT|R|RxPDO CSV / Mapping 2|
|1603:0|USINT|R|RxPDO debug / Count|
|1603:1|UDINT|R|RxPDO debug / Mapping 1|
|1603:2|UDINT|R|RxPDO debug / Mapping 2|
|1603:3|UDINT|R|RxPDO debug / Mapping 3|
|1603:4|UDINT|R|RxPDO debug / Mapping 4|
|1603:5|UDINT|R|RxPDO debug / Mapping 5|
|1603:6|UDINT|R|RxPDO debug / Mapping 6|
|1603:7|UDINT|R|RxPDO debug / Mapping 7|
|1603:8|UDINT|R|RxPDO debug / Mapping 8|
|1603:9|UDINT|R|RxPDO debug / Mapping 9|
|1603:10|UDINT|R|RxPDO debug / Mapping 10|
|1A00:0|USINT|R|TxPDO standard / Count|
|1A00:1|UDINT|R|TxPDO standard / Mapping 1|
|1A00:2|UDINT|R|TxPDO standard / Mapping 2|
|1A00:3|UDINT|R|TxPDO standard / Mapping 3|
|1A00:4|UDINT|R|TxPDO standard / Mapping 4|
|1A00:5|UDINT|R|TxPDO standard / Mapping 5|
|1A00:6|UDINT|R|TxPDO standard / Mapping 6|
|1A00:7|UDINT|R|TxPDO standard / Mapping 7|
|1A00:8|UDINT|R|TxPDO standard / Mapping 8|
|1A00:9|UDINT|R|TxPDO standard / Mapping 9|
|1A01:0|USINT|R|TxPDO CSP / Count|
|1A01:1|UDINT|R|TxPDO CSP / Mapping 1|
|1A01:2|UDINT|R|TxPDO CSP / Mapping 2|
|1A02:0|USINT|R|TxPDO CSV / Count|
|1A02:1|UDINT|R|TxPDO CSV / Mapping 1|
|1A02:2|UDINT|R|TxPDO CSV / Mapping 2|
|1A03:0|USINT|R|TxPDO debug / Count|
|1A03:1|UDINT|R|TxPDO debug / Mapping 1|
|1A03:2|UDINT|R|TxPDO debug / Mapping 2|
|1A03:3|UDINT|R|TxPDO debug / Mapping 3|
|1A03:4|UDINT|R|TxPDO debug / Mapping 4|
|1A03:5|UDINT|R|TxPDO debug / Mapping 5|
|1A03:6|UDINT|R|TxPDO debug / Mapping 6|
|1A03:7|UDINT|R|TxPDO debug / Mapping 7|
|1A03:8|UDINT|R|TxPDO debug / Mapping 8|
|1A03:9|UDINT|R|TxPDO debug / Mapping 9|
|1A03:10|UDINT|R|TxPDO debug / Mapping 10|
|1A03:11|UDINT|R|TxPDO debug / Mapping 11|
|1A03:12|UDINT|R|TxPDO debug / Mapping 12|
|1C00:0|USINT|ro|Sync manager type / SubIndex 000|
|1C00:-|DT1C00ARR|ro|Sync manager type / Elements|
|1C12:0|USINT|RP|RxPDO assign / Count|
|1C12:1|UINT|RP|RxPDO assign / Rx mapping|
|1C13:0|USINT|RP|TxPDO assign / Count|
|1C13:1|UINT|RP|TxPDO assign / Tx mapping|
|1C32:0|USINT|ro|SM output parameter / SubIndex 000|
|1C32:1|UINT|rw|SM output parameter / Synchronization Type|
|1C32:2|UDINT|ro|SM output parameter / Cycle Time|
|1C32:4|UINT|ro|SM output parameter / Synchronization Types supported|
|1C32:5|UDINT|ro|SM output parameter / Minimum Cycle Time|
|1C32:6|UDINT|ro|SM output parameter / Calc and Copy Time|
|1C32:8|UINT|rw|SM output parameter / Get Cycle Time|
|1C32:9|UDINT|ro|SM output parameter / Delay Time|
|1C32:10|UDINT|rw|SM output parameter / Sync0 Cycle Time|
|1C32:11|UINT|ro|SM output parameter / SM-Event Missed|
|1C32:12|UINT|ro|SM output parameter / Cycle Time Too Small|
|1C32:32|BOOL|ro|SM output parameter / Sync Error|
|1C33:0|USINT|ro|SM input parameter / SubIndex 000|
|1C33:1|UINT|rw|SM input parameter / Synchronization Type|
|1C33:2|UDINT|ro|SM input parameter / Cycle Time|
|1C33:4|UINT|ro|SM input parameter / Synchronization Types supported|
|1C33:5|UDINT|ro|SM input parameter / Minimum Cycle Time|
|1C33:6|UDINT|ro|SM input parameter / Calc and Copy Time|
|1C33:8|UINT|rw|SM input parameter / Get Cycle Time|
|1C33:9|UDINT|ro|SM input parameter / Delay Time|
|1C33:10|UDINT|rw|SM input parameter / Sync0 Cycle Time|
|1C33:11|UINT|ro|SM input parameter / SM-Event Missed|
|1C33:12|UINT|ro|SM input parameter / Cycle Time Too Small|
|1C33:32|BOOL|ro|SM input parameter / Sync Error|
|2000|UINT|RP|Parameter ID or fixture key|
|2001|REAL|R|Selected draft value|
|2002|REAL|RP|Calibration reference|
|2003|UINT|RP|Command|
|2004|UINT|R|Last result|
|2005|UINT|R|Parameter schema|
|2100|UINT|R|Axis flags|
|2101|UINT|R|Master sequence|
|2102|UINT|R|Applied sequence|
|2103|UDINT|R|ADC timestamp [cycles]|
|2104|INT|R|Iq [mA]|
|2110|UDINT|R|axis_bus.valid_frames|
|2111|UDINT|R|axis_bus.commands|
|2112|UDINT|R|axis_bus.timeouts|
|2113|UDINT|R|axis_bus.missed_sync|
|2114|UDINT|R|axis_bus.overwritten|
|2115|UDINT|R|axis_bus.rx_period_cycles|
|2116|UDINT|R|axis_bus.sync_period_cycles|
|2117|UDINT|R|axis_bus.peak_jitter_cycles|
|2118|UDINT|R|axis_bus.age_ticks|
|2119|UDINT|R|axis_bus.dc|
|211A|UDINT|R|axis_bus.timed_out|
|211B|UDINT|R|axis_bus.running|
|211C|UDINT|R|axis_bus.sync_count|
|211D|UDINT|R|axis_bus.sync1_count|
|211E|UDINT|R|axis_bus.lost_dc|
|211F|UDINT|R|axis_bus.jitter_events|
|2120|UDINT|R|axis_bus.rx_count|
|2121|UDINT|R|axis_bus.last_sync|
|2122|UDINT|R|axis_bus.last_rx|
|2123|UDINT|R|axis_bus.peak_latch_delay|
|2124|UDINT|R|axis_bus.peak_rx_delay|
|2125|UDINT|R|axis_bus.peak_feedback_age|
|2126|UDINT|R|axis_bus.peak_sync_irq|
|2127|UDINT|R|axis_bus.peak_pdi_irq|
|2128|UDINT|R|axis_bus.peak_pdo_in|
|2129|UDINT|R|axis_bus.peak_pdo_out|
|212A|UDINT|R|axis_bus.peak_spi3|
|212B|UDINT|R|axis_bus.peak_transport|
|212C|UDINT|R|axis_bus.peak_sync_phase|
|212D|UDINT|R|axis_bus.spi_errors|
|212E|UDINT|R|axis_bus.csr_errors|
|212F|UDINT|R|axis_bus.fifo_errors|
|2130|UDINT|R|axis_bus.init_errors|
|2131|UDINT|R|axis_bus.emcy_dropped|
|2132|UDINT|R|axis_bus.rx_jitter_cycles|
|2133|UDINT|R|axis_bus.sync_phase|
|2134|UDINT|R|axis_bus.peak_exti_dispatch|
|2135|UDINT|R|axis_bus.al_code|
|2136|UDINT|R|axis_bus.al_state|
|2137|REAL|R|axis_bus.reference_deg|
|2140|DINT|R|SYNC0 signed period error [cycles]|
|2141|UDINT|R|Peak current loop [cycles]|
|2142|UDINT|R|Peak speed loop [cycles]|
|2143|UDINT|R|Peak position loop [cycles]|
|2150|UDINT|R|axis_fault_log.sequence|
|2151|UDINT|R|axis_fault_log.tick|
|2152|UDINT|R|axis_fault_log.code|
|2153|UDINT|R|axis_fault_log.control|
|2154|REAL|R|axis_fault_log.position_deg|
|2155|REAL|R|axis_fault_log.rpm|
|2156|REAL|R|axis_fault_log.iq|
|2200|UDINT|R|axis_monitor.samples|
|2201|UDINT|R|axis_monitor.revision|
|2202|UDINT|R|axis_monitor.loaded_at_boot|
|2203|UDINT|R|axis_monitor.energized|
|2204|UDINT|R|axis_monitor.fault|
|2205|UDINT|R|axis_monitor.aligned|
|2206|UDINT|R|axis_monitor.homed|
|2207|UDINT|R|axis_monitor.locked|
|2208|UDINT|R|axis_monitor.calibrating|
|2209|UDINT|R|axis_monitor.storage_warning|
|220A|UDINT|R|axis_monitor.status|
|220B|UDINT|R|axis_monitor.trip|
|220C|UDINT|R|axis_monitor.raw_count|
|220D|UDINT|R|axis_monitor.bad_frames|
|220E|UDINT|R|axis_monitor.unlocks|
|220F|UDINT|R|axis_monitor.cal_stage|
|2210|UDINT|R|axis_monitor.cal_reason|
|2211|UDINT|R|axis_monitor.peak_cycles|
|2212|UDINT|R|axis_monitor.overruns|
|2213|UDINT|R|axis_monitor.late_intervals|
|2214|UDINT|R|axis_monitor.peak_write_cycles|
|2215|UDINT|R|axis_monitor.half_period_misses|
|2216|UDINT|R|axis_monitor.peak_spi|
|2217|UDINT|R|axis_monitor.peak_feedback|
|2218|UDINT|R|axis_monitor.peak_drive|
|2219|UDINT|R|axis_monitor.peak_calibration|
|221A|UDINT|R|axis_monitor.peak_adc|
|221B|UDINT|R|axis_monitor.peak_interval|
|221C|UDINT|R|axis_monitor.missing_adc|
|221D|REAL|R|axis_monitor.ia|
|221E|REAL|R|axis_monitor.ib|
|221F|REAL|R|axis_monitor.ic|
|2220|REAL|R|axis_monitor.id|
|2221|REAL|R|axis_monitor.iq|
|2222|REAL|R|axis_monitor.iq_target|
|2223|REAL|R|axis_monitor.vd|
|2224|REAL|R|axis_monitor.vq|
|2225|REAL|R|axis_monitor.speed_ff_a|
|2226|REAL|R|axis_monitor.dob_a|
|2227|REAL|R|axis_monitor.motor_deg|
|2228|REAL|R|axis_monitor.mechanical_rad|
|2229|REAL|R|axis_monitor.electrical_rad|
|222A|REAL|R|axis_monitor.park_rad|
|222B|REAL|R|axis_monitor.inverse_rad|
|222C|REAL|R|axis_monitor.corrected_count|
|222D|REAL|R|axis_monitor.velocity_rad_s|
|222E|REAL|R|axis_monitor.electrical_rad_s|
|222F|REAL|R|axis_monitor.joint_rad|
|2230|REAL|R|axis_monitor.user_rad|
|2231|REAL|R|axis_monitor.innovation_rad|
|2232|REAL|R|axis_monitor.cal_peak|
|2233|REAL|R|axis_monitor.cal_rms|
|2234|REAL|R|axis_monitor.cal_repeat|
|2235|REAL|R|axis_monitor.inferred_poles|
|2250|UDINT|R|axis_sense.lost_bus|
|2251|UDINT|R|axis_sense.clipped|
|2252|UDINT|R|axis_sense.result|
|2253|UDINT|R|axis_sense.bus_valid|
|2254|UDINT|R|axis_sense.zero_valid|
|2255|UDINT|R|axis_sense.busy|
|2256|UDINT|R|axis_sense.raw[0]|
|2257|UDINT|R|axis_sense.raw[1]|
|2258|UDINT|R|axis_sense.raw[2]|
|2259|UDINT|R|axis_sense.raw[3]|
|225A|REAL|R|axis_sense.bus_raw_v|
|225B|REAL|R|axis_sense.bus_v|
|225C|REAL|R|axis_sense.zero[0]|
|225D|REAL|R|axis_sense.zero[1]|
|225E|REAL|R|axis_sense.zero[2]|
|225F|REAL|R|axis_sense.gain|
|2260|REAL|R|axis_sense.sigma[0]|
|2261|REAL|R|axis_sense.sigma[1]|
|2262|REAL|R|axis_sense.sigma[2]|
|2263|REAL|R|axis_sense.sigma[3]|
|2270|REAL|R|Joint velocity [rad/s]|
|2271|REAL|R|Estimated motor torque [Nm]|
|2272|REAL|R|Estimated joint torque [Nm]|
|2273|UDINT|R|Peak ADC entry jitter [cycles]|
|2274|UDINT|R|Peak PDO to outer loop [cycles]|
|2300|UDINT|R|Motor NTC status|
|2301|UDINT|R|Motor NTC adc|
|2302|UDINT|R|Motor NTC stamp|
|2303|UDINT|R|Motor NTC rejected|
|2304|UDINT|R|Motor NTC samples|
|2305|UDINT|R|Motor NTC warning|
|2306|UDINT|R|Motor NTC hot|
|2307|REAL|R|Motor NTC raw_c|
|2308|REAL|R|Motor NTC ohms|
|2309|REAL|R|Motor NTC celsius|
|230A|REAL|R|Motor NTC rate|
|230B|REAL|R|Motor NTC peak|
|230C|REAL|R|Motor NTC fraction|
|2310|UDINT|R|Board NTC status|
|2311|UDINT|R|Board NTC adc|
|2312|UDINT|R|Board NTC stamp|
|2313|UDINT|R|Board NTC rejected|
|2314|UDINT|R|Board NTC samples|
|2315|UDINT|R|Board NTC warning|
|2316|UDINT|R|Board NTC hot|
|2317|REAL|R|Board NTC raw_c|
|2318|REAL|R|Board NTC ohms|
|2319|REAL|R|Board NTC celsius|
|231A|REAL|R|Board NTC rate|
|231B|REAL|R|Board NTC peak|
|231C|REAL|R|Board NTC fraction|
|2320|UDINT|R|axis_guard.limit.peak_ms|
|2321|UDINT|R|axis_guard.limit.stall_ms|
|2322|UDINT|R|axis_guard.limit.stable_ms|
|2323|UDINT|R|axis_guard.limit.hot_load|
|2324|REAL|R|axis_guard.limit.heat|
|2325|REAL|R|axis_guard.limit.fraction|
|2326|REAL|R|axis_guard.limit.thermal|
|2327|REAL|R|axis_guard.limit.allowed_a|
|2328|REAL|R|axis_guard.limit.allowed_iq|
|2329|REAL|R|axis_guard.limit.allowed_nm|
|232A|REAL|R|axis_guard.limit.equivalent_a|
|2330|UDINT|R|axis_guard.faults.active|
|2331|UDINT|R|axis_guard.faults.latched|
|2332|UDINT|R|axis_guard.faults.warnings|
|2333|UDINT|R|axis_guard.faults.first|
|2334|UDINT|R|axis_guard.faults.highest|
|2335|UDINT|R|axis_guard.faults.action|
|2336|UDINT|R|axis_guard.faults.head|
|2337|UDINT|R|axis_guard.faults.total|
|2340|UDINT|R|axis_guard.sensor_age|
|2341|UDINT|R|axis_guard.dma_errors|
|2342|UDINT|R|axis_guard.ready|
|2343|UDINT|R|axis_guard.verified|
|2344|UDINT|R|axis_guard.watchdog_on|
|2345|UDINT|R|axis_guard.stopping|
|2346|UDINT|R|axis_guard.fast|
|2347|UDINT|R|axis_guard.slow|
|2348|UDINT|R|axis_guard.ms|
|2350|UDINT|R|axis_guard.health.unhealthy|
|2351|UDINT|R|axis_guard.health.late|
|2352|UDINT|R|axis_guard.health.feeds|
|2353|UDINT|R|axis_guard.health.reset_flags|
|2354|UDINT|R|axis_guard.health.peak_fast|
|2355|UDINT|R|axis_guard.health.peak_ms|
|2356|UDINT|R|axis_guard.health.peak_temperature|
|2357|UDINT|R|axis_guard.health.age.adc|
|2358|UDINT|R|axis_guard.health.age.current|
|2359|UDINT|R|axis_guard.health.age.main|
|235A|UDINT|R|axis_guard.health.age.temperature|
|235B|UDINT|R|axis_guard.health.age.ethercat|
|2360|UDINT|R|Fault count bit 0|
|2361|UDINT|R|Fault count bit 1|
|2362|UDINT|R|Fault count bit 2|
|2363|UDINT|R|Fault count bit 3|
|2364|UDINT|R|Fault count bit 4|
|2365|UDINT|R|Fault count bit 5|
|2366|UDINT|R|Fault count bit 6|
|2367|UDINT|R|Fault count bit 7|
|2368|UDINT|R|Fault count bit 8|
|2369|UDINT|R|Fault count bit 9|
|236A|UDINT|R|Fault count bit 10|
|236B|UDINT|R|Fault count bit 11|
|236C|UDINT|R|Fault count bit 12|
|236D|UDINT|R|Fault count bit 13|
|236E|UDINT|R|Fault count bit 14|
|236F|UDINT|R|Fault count bit 15|
|2370|UDINT|R|Fault count bit 16|
|2371|UDINT|R|Fault count bit 17|
|2372|UDINT|R|Fault count bit 18|
|2373|UDINT|R|Fault count bit 19|
|2374|UDINT|R|Fault count bit 20|
|2375|UDINT|R|Fault count bit 21|
|2376|UDINT|R|Fault count bit 22|
|2377|UDINT|R|Fault count bit 23|
|2378|UDINT|R|Fault count bit 24|
|2379|UDINT|R|Fault count bit 25|
|237A|UDINT|R|Fault count bit 26|
|237B|UDINT|R|Fault count bit 27|
|237C|UDINT|R|Fault count bit 28|
|237D|UDINT|R|Fault count bit 29|
|237E|UDINT|R|Fault count bit 30|
|2400|UDINT|R|Origin stamp|
|2401|UDINT|R|Origin tick|
|2402|UDINT|R|Origin causes|
|2403|UDINT|R|Origin status|
|2404|UDINT|R|Origin mode|
|2405|UDINT|R|Origin al|
|2406|UDINT|R|Origin cycles|
|2407|UDINT|R|Origin pwm|
|2408|REAL|R|Origin ia|
|2409|REAL|R|Origin ib|
|240A|REAL|R|Origin ic|
|240B|REAL|R|Origin id|
|240C|REAL|R|Origin iq|
|240D|REAL|R|Origin target|
|240E|REAL|R|Origin volts|
|240F|REAL|R|Origin motor_c|
|2410|REAL|R|Origin board_c|
|2411|REAL|R|Origin load|
|2412|REAL|R|Origin rpm|
|2413|REAL|R|Origin position|
|2420|UDINT|R|Event -0 stamp|
|2421|UDINT|R|Event -0 tick|
|2422|UDINT|R|Event -0 causes|
|2423|UDINT|R|Event -0 status|
|2424|UDINT|R|Event -0 mode|
|2425|UDINT|R|Event -0 al|
|2426|UDINT|R|Event -0 cycles|
|2427|UDINT|R|Event -0 pwm|
|2428|REAL|R|Event -0 ia|
|2429|REAL|R|Event -0 ib|
|242A|REAL|R|Event -0 ic|
|242B|REAL|R|Event -0 id|
|242C|REAL|R|Event -0 iq|
|242D|REAL|R|Event -0 target|
|242E|REAL|R|Event -0 volts|
|242F|REAL|R|Event -0 motor_c|
|2430|REAL|R|Event -0 board_c|
|2431|REAL|R|Event -0 load|
|2432|REAL|R|Event -0 rpm|
|2433|REAL|R|Event -0 position|
|3064|REAL|RP|100 d.kp [V/A]|
|3065|REAL|RP|101 d.ki [V/A/s]|
|3066|REAL|RP|102 d.kd [V*s/A]|
|3067|REAL|RP|103 d.d_hz [Hz]|
|3068|REAL|RP|104 d.i_limit [V]|
|306E|REAL|RP|110 q.kp [V/A]|
|306F|REAL|RP|111 q.ki [V/A/s]|
|3070|REAL|RP|112 q.kd [V*s/A]|
|3071|REAL|RP|113 q.d_hz [Hz]|
|3072|REAL|RP|114 q.i_limit [V]|
|3078|REAL|RP|120 speed.kp [A/rpm]|
|3079|REAL|RP|121 speed.ki [A/rpm/s]|
|307A|REAL|RP|122 speed.kd [A*s/rpm]|
|307B|REAL|RP|123 speed.d_hz [Hz]|
|307C|REAL|RP|124 speed.i_limit [A]|
|3082|REAL|RP|130 position.kp [rpm/deg]|
|3083|REAL|RP|131 position.ki [rpm/deg/s]|
|3084|REAL|RP|132 position.kd [rpm*s/deg]|
|3085|REAL|RP|133 position.d_hz [Hz]|
|3086|REAL|RP|134 position.i_limit [rpm]|
|30C8|REAL|RP|200 speed_hz [Hz]|
|30C9|REAL|RP|201 position_hz [Hz]|
|30D2|REAL|RP|210 current_a [A]|
|30D3|REAL|RP|211 position_rpm [rpm]|
|30D4|REAL|RP|212 max_rpm [rpm]|
|30D5|REAL|RP|213 id_a [A]|
|30DC|REAL|RP|220 current_tau_ms [ms]|
|30DD|REAL|RP|221 speed_tau_ms [ms]|
|30DE|REAL|RP|222 position_tau_ms [ms]|
|312C|REAL|RP|300 kt [Nm/A]|
|312D|REAL|RP|301 ld [H]|
|312E|REAL|RP|302 lq [H]|
|312F|REAL|RP|303 flux [Wb]|
|3130|REAL|RP|304 inertia [kg*m^2]|
|3131|REAL|RP|305 friction [Nm*s/rad]|
|3132|REAL|RP|306 rs [ohm]|
|3190|REAL|RP|400 pll_on [bool]|
|3191|REAL|RP|401 pll_hz [Hz]|
|3192|REAL|RP|402 pll_damping [1]|
|319A|REAL|RP|410 dq_ff [bool]|
|319B|REAL|RP|411 position_ff [1]|
|319C|REAL|RP|412 speed_ff [1]|
|319D|REAL|RP|413 ff_limit_a [A]|
|31A4|REAL|RP|420 dob_on [bool]|
|31A5|REAL|RP|421 dob_hz [Hz]|
|31A6|REAL|RP|422 dob_gain [1]|
|31A7|REAL|RP|423 dob_limit_a [A]|
|31F4|REAL|RP|500 ia_gain [1]|
|31F5|REAL|RP|501 ib_gain [1]|
|31F6|REAL|RP|502 ic_gain [1]|
|31F7|REAL|RP|503 bus_gain [1]|
|31FE|REAL|RP|510 current_lp_hz [Hz]|
|31FF|REAL|RP|511 bus_lp_hz [Hz]|
|3200|REAL|RP|512 current_notch_hz [Hz]|
|3201|REAL|RP|513 bus_notch_hz [Hz]|
|3202|REAL|RP|514 notch_q [1]|
|3258|REAL|R|600 encoder.bits [bit]|
|3259|REAL|R|601 encoder.direction [sign]|
|325A|REAL|RP|602 encoder.poles [pairs]|
|325B|REAL|RP|603 encoder.ratio [1]|
|325C|REAL|RP|604 encoder.output_sign [sign]|
|325D|REAL|R|605 encoder.motor_zero [rad]|
|325E|REAL|R|606 encoder.electric_zero [rad]|
|325F|REAL|R|607 encoder.joint_index [rad]|
|3260|REAL|RP|608 encoder.user_zero [rad]|
|3261|REAL|R|609 encoder.calibrated [bool]|
|3262|REAL|R|610 encoder.residual [rad]|
|3263|REAL|R|611 encoder.repeat_error [rad]|
|3264|REAL|R|612 encoder.index_valid [bool]|
|3265|REAL|R|613 encoder.motor_valid [bool]|
|3266|REAL|RP|614 encoder.lut_on [bool]|
|3267|REAL|RP|615 encoder.sensor_us [us]|
|3268|REAL|RP|616 encoder.read_skew_us [us]|
|3269|REAL|RP|617 encoder.pwm_us [us]|
|326A|REAL|RP|618 encoder.phase_limit [rad]|
|326B|REAL|RP|619 encoder.prediction [order]|
|326C|REAL|RP|620 encoder.overspeed [rpm]|
|326D|REAL|RP|621 encoder.jump [count]|
|326E|REAL|RP|622 encoder.bad_limit [frame]|
|326F|REAL|RP|623 encoder.freeze_ms [ms]|
|3270|REAL|RP|624 encoder.unlock_rad [rad]|
|3271|REAL|RP|625 encoder.cal_v [V]|
|3272|REAL|RP|626 encoder.cal_error [rad]|
|3273|REAL|RP|627 encoder.filter_us [us]|
|3274|REAL|RP|628 encoder.home_tol [rad]|
|3275|REAL|RP|629 encoder.speed_cutoff [Hz]|
|32BC|REAL|RP|700 encoder.lut[0] [count]|
|32BD|REAL|RP|701 encoder.lut[1] [count]|
|32BE|REAL|RP|702 encoder.lut[2] [count]|
|32BF|REAL|RP|703 encoder.lut[3] [count]|
|32C0|REAL|RP|704 encoder.lut[4] [count]|
|32C1|REAL|RP|705 encoder.lut[5] [count]|
|32C2|REAL|RP|706 encoder.lut[6] [count]|
|32C3|REAL|RP|707 encoder.lut[7] [count]|
|32C4|REAL|RP|708 encoder.lut[8] [count]|
|32C5|REAL|RP|709 encoder.lut[9] [count]|
|32C6|REAL|RP|710 encoder.lut[10] [count]|
|32C7|REAL|RP|711 encoder.lut[11] [count]|
|32C8|REAL|RP|712 encoder.lut[12] [count]|
|32C9|REAL|RP|713 encoder.lut[13] [count]|
|32CA|REAL|RP|714 encoder.lut[14] [count]|
|32CB|REAL|RP|715 encoder.lut[15] [count]|
|32CC|REAL|RP|716 encoder.lut[16] [count]|
|32CD|REAL|RP|717 encoder.lut[17] [count]|
|32CE|REAL|RP|718 encoder.lut[18] [count]|
|32CF|REAL|RP|719 encoder.lut[19] [count]|
|32D0|REAL|RP|720 encoder.lut[20] [count]|
|32D1|REAL|RP|721 encoder.lut[21] [count]|
|32D2|REAL|RP|722 encoder.lut[22] [count]|
|32D3|REAL|RP|723 encoder.lut[23] [count]|
|32D4|REAL|RP|724 encoder.lut[24] [count]|
|32D5|REAL|RP|725 encoder.lut[25] [count]|
|32D6|REAL|RP|726 encoder.lut[26] [count]|
|32D7|REAL|RP|727 encoder.lut[27] [count]|
|32D8|REAL|RP|728 encoder.lut[28] [count]|
|32D9|REAL|RP|729 encoder.lut[29] [count]|
|32DA|REAL|RP|730 encoder.lut[30] [count]|
|32DB|REAL|RP|731 encoder.lut[31] [count]|
|3320|REAL|RP|800 cycle_us [us]|
|3321|REAL|RP|801 timeout_ms [ms]|
|3322|REAL|RP|802 require_dc [bool]|
|3323|REAL|RP|803 interpolate [bool]|
|3324|REAL|RP|804 rated_mnm [mNm]|
|3325|REAL|RP|805 rated_ma [mA]|
|3326|REAL|RP|806 efficiency [1]|
|3327|REAL|RP|807 torque_limit [permille]|
|3328|REAL|RP|808 accel [rpm/s]|
|3329|REAL|RP|809 decel [rpm/s]|
|332A|REAL|RP|810 quick_decel [rpm/s]|
|332B|REAL|RP|811 torque_slew [permille/s]|
|332C|REAL|RP|812 follow_deg [deg]|
|332D|REAL|RP|813 enable_deg [deg]|
|332E|REAL|RP|814 jitter_us [us]|
|332F|REAL|RP|815 stop_ms [ms]|
|3330|REAL|RP|816 following_ms [ms]|
|3331|REAL|RP|817 step_deg [deg]|
|3332|REAL|RP|818 home_deg [deg]|
|3384|REAL|RP|900 ntc[0].r25 [ohm]|
|3385|REAL|RP|901 ntc[0].beta [K]|
|3386|REAL|RP|902 ntc[0].series [ohm]|
|3387|REAL|RP|903 ntc[0].high_side [bool]|
|3388|REAL|RP|904 ntc[0].offset [degC]|
|3389|REAL|RP|905 ntc[0].tau_ms [ms]|
|338A|REAL|RP|906 ntc[0].min_c [degC]|
|338B|REAL|RP|907 ntc[0].max_c [degC]|
|338C|REAL|RP|908 ntc[0].warn_c [degC]|
|338D|REAL|RP|909 ntc[0].reduce_c [degC]|
|338E|REAL|RP|910 ntc[0].stop_c [degC]|
|338F|REAL|RP|911 ntc[0].recover_c [degC]|
|3390|REAL|RP|912 ntc[0].hyst_c [degC]|
|3391|REAL|RP|913 ntc[0].confirm_ms [ms]|
|3398|REAL|RP|920 ntc[1].r25 [ohm]|
|3399|REAL|RP|921 ntc[1].beta [K]|
|339A|REAL|RP|922 ntc[1].series [ohm]|
|339B|REAL|RP|923 ntc[1].high_side [bool]|
|339C|REAL|RP|924 ntc[1].offset [degC]|
|339D|REAL|RP|925 ntc[1].tau_ms [ms]|
|339E|REAL|RP|926 ntc[1].min_c [degC]|
|339F|REAL|RP|927 ntc[1].max_c [degC]|
|33A0|REAL|RP|928 ntc[1].warn_c [degC]|
|33A1|REAL|RP|929 ntc[1].reduce_c [degC]|
|33A2|REAL|RP|930 ntc[1].stop_c [degC]|
|33A3|REAL|RP|931 ntc[1].recover_c [degC]|
|33A4|REAL|RP|932 ntc[1].hyst_c [degC]|
|33A5|REAL|RP|933 ntc[1].confirm_ms [ms]|
|33B6|REAL|RP|950 protect.sample_ms [ms]|
|33B7|REAL|RP|951 protect.stale_ms [ms]|
|33B8|REAL|RP|952 protect.rise_s [1/s]|
|33B9|REAL|RP|953 protect.continuous_a [A]|
|33BA|REAL|RP|954 protect.peak_a [A]|
|33BB|REAL|RP|955 protect.trip_a [A]|
|33BC|REAL|RP|956 protect.peak_ms [ms]|
|33BD|REAL|RP|957 protect.heat_ms [ms]|
|33BE|REAL|RP|958 protect.cool_ms [ms]|
|33BF|REAL|RP|959 protect.heat_reset [1]|
|33C0|REAL|RP|960 protect.stall_ref [rpm]|
|33C1|REAL|RP|961 protect.stall_speed [rpm]|
|33C2|REAL|RP|962 protect.stall_deg [deg]|
|33C3|REAL|RP|963 protect.stall_ratio [1]|
|33C4|REAL|RP|964 protect.stall_ms [ms]|
|33C5|REAL|RP|965 protect.uv [V]|
|33C6|REAL|RP|966 protect.ov [V]|
|33C7|REAL|RP|967 protect.bus_hyst [V]|
|33C8|REAL|RP|968 protect.sum_a [A]|
|33C9|REAL|RP|969 protect.sum_ticks [frame]|
|33CA|REAL|RP|970 protect.reset_ms [ms]|
|33CB|REAL|RP|971 protect.health_ms [ms]|
|33CC|REAL|RP|972 protect.late_limit [frame]|
|33CD|REAL|RP|973 protect.zero_tol [count]|
|603F|UINT|R|Error code|
|6040|UINT|R|Controlword|
|6041|UINT|R|Statusword|
|605A|INT|R|Quick stop option code|
|6060|SINT|R|Modes of operation|
|6061|SINT|R|Modes of operation display|
|6064|DINT|R|Position actual value [0.0001 deg]|
|606C|DINT|R|Velocity actual value [rpm]|
|6071|INT|R|Target torque [permille]|
|6072|UINT|RP|Max torque [permille]|
|6075|UDINT|RP|Motor rated current [mA]|
|6076|UDINT|RP|Motor rated torque [mNm]|
|6077|INT|R|Torque actual value [permille]|
|607A|DINT|R|Target position [0.0001 deg]|
|607C|DINT|RP|Home offset [0.0001 deg]|
|607D:0|USINT|R|Software position limit / Count|
|607D:1|DINT|RP|Software position limit / Minimum|
|607D:2|DINT|RP|Software position limit / Maximum|
|6080|UDINT|RP|Max motor speed [rpm]|
|6081|UDINT|RP|Profile velocity [rpm]|
|6083|UDINT|RP|Profile acceleration [rpm/s]|
|6084|UDINT|RP|Profile deceleration [rpm/s]|
|6085|UDINT|RP|Quick stop deceleration [rpm/s]|
|6098|SINT|R|Homing method (unsupported)|
|60B0|DINT|R|Position offset [0.0001 deg]|
|60B1|DINT|R|Velocity offset [rpm]|
|60B2|INT|R|Torque offset [permille]|
|60C2:0|USINT|R|Interpolation time period / Count|
|60C2:1|USINT|R|Interpolation time period / Value|
|60C2:2|SINT|R|Interpolation time period / Exponent|
|60F4|DINT|R|Following error actual value|
|60FF|DINT|R|Target velocity [rpm]|
|6502|UDINT|R|Supported drive modes|

## PDO byte layout

Little endian. Offsets in bytes. Pair the same suffix on SM2 and SM3.

### 1600 RxPDO standard (24 B)

|Offset|Index|Type|Name|
|---|---|---|---|
|0|6040|UINT|Controlword|
|2|607A|DINT|Target position [0.0001 deg]|
|6|60FF|DINT|Target velocity [rpm]|
|10|6060|SINT|Modes of operation|
|11|0000|USINT|Padding|
|12|6071|INT|Target torque [permille]|
|14|60B0|DINT|Position offset [0.0001 deg]|
|18|60B1|DINT|Velocity offset [rpm]|
|22|60B2|INT|Torque offset [permille]|

### 1601 RxPDO CSP (6 B)

|Offset|Index|Type|Name|
|---|---|---|---|
|0|6040|UINT|Controlword|
|2|607A|DINT|Target position [0.0001 deg]|

### 1602 RxPDO CSV (6 B)

|Offset|Index|Type|Name|
|---|---|---|---|
|0|6040|UINT|Controlword|
|2|60FF|DINT|Target velocity [rpm]|

### 1603 RxPDO debug (26 B)

|Offset|Index|Type|Name|
|---|---|---|---|
|0|6040|UINT|Controlword|
|2|607A|DINT|Target position [0.0001 deg]|
|6|60FF|DINT|Target velocity [rpm]|
|10|6060|SINT|Modes of operation|
|11|0000|USINT|Padding|
|12|6071|INT|Target torque [permille]|
|14|60B0|DINT|Position offset [0.0001 deg]|
|18|60B1|DINT|Velocity offset [rpm]|
|22|60B2|INT|Torque offset [permille]|
|24|2101|UINT|Master sequence|

### 1A00 TxPDO standard (22 B)

|Offset|Index|Type|Name|
|---|---|---|---|
|0|6041|UINT|Statusword|
|2|6064|DINT|Position actual value [0.0001 deg]|
|6|606C|DINT|Velocity actual value [rpm]|
|10|6061|SINT|Modes of operation display|
|11|0000|USINT|Padding|
|12|6077|INT|Torque actual value [permille]|
|14|603F|UINT|Error code|
|16|60F4|DINT|Following error actual value|
|20|2100|UINT|Axis flags|

### 1A01 TxPDO CSP (6 B)

|Offset|Index|Type|Name|
|---|---|---|---|
|0|6041|UINT|Statusword|
|2|6064|DINT|Position actual value [0.0001 deg]|

### 1A02 TxPDO CSV (6 B)

|Offset|Index|Type|Name|
|---|---|---|---|
|0|6041|UINT|Statusword|
|2|606C|DINT|Velocity actual value [rpm]|

### 1A03 TxPDO debug (30 B)

|Offset|Index|Type|Name|
|---|---|---|---|
|0|6041|UINT|Statusword|
|2|6064|DINT|Position actual value [0.0001 deg]|
|6|606C|DINT|Velocity actual value [rpm]|
|10|6061|SINT|Modes of operation display|
|11|0000|USINT|Padding|
|12|6077|INT|Torque actual value [permille]|
|14|603F|UINT|Error code|
|16|60F4|DINT|Following error actual value|
|20|2100|UINT|Axis flags|
|22|2102|UINT|Applied sequence|
|24|2103|UDINT|ADC timestamp [cycles]|
|28|2104|INT|Iq [mA]|
