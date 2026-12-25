#pragma once

/**
 * @file ServoProfile.hpp
 * @brief Schema graph for the machine.servo.* surface (ServoMagigianPlan §2.9).
 *
 * Mirrors CiA402MachineProfile.hpp: declares the tagged-struct wire
 * contract for the servo testbench IO surface. The C++ service encodes
 * payloads with the same tagged layout the schema describes; clients
 * (TetherWebUI) generate types from the manifest.
 *
 * Keys live in a private namespace: key[0] = 'S', key[15] = id, so they
 * can never collide with machine.cia402 or drive-snapshot keys.
 */

#include "tether/io/Schema.hpp"
#include "tether/io/SchemaCatalog.hpp"
#include "tether/io/SchemaDigest.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace tether::io::servo {

inline constexpr std::string_view kServoProfileName = "machine.servo.v1";
inline constexpr uint32_t kServoProfileVersion = 1;

enum class ServoSchemaId : uint8_t {
    Bool = 1, U8, U16, U32, U64, I32, F64,
    String64, String128, String512,
    U8Array, F64Array, U64Array, StringArray,
    TestParam, TestParamArray,
    ParamValue, ParamValueArray,
    TestSpec, TestSpecArray,
    TestConfig,
    Capabilities,
    ValidationReport,
    ExecStatus,
    RunListEntry, RunListEntryArray, RunList,
    ScalarMetric, ScalarMetricArray,
    TextMetric, TextMetricArray,
    RunEvent, RunEventArray,
    ScalingConfig, LimitsConfig,
    AxisFeedback, AxisInfo, AxisInfoArray, AxesResult,
    OptionalScaling, OptionalLimits,
    AxesConfigureRequest, AxesConfigureResult,
    ControlResult,
    StoragePolicy, StorageStatus,
    CompareRow, CompareRowArray, CompareRequest, CompareResult,
    ChunkBytes,
    RunExport,
    RunInfo,
    TraceSample, TraceSampleArray,
    TestConfigArray,
    Sequence, SequenceArray,
    TuneReport,
    HeatmapRequest, HeatmapGrid,
    F64GridArray,
};

constexpr SchemaKey servoSchemaKey(ServoSchemaId id) {
    SchemaKey key{};
    key[0] = static_cast<uint8_t>('S');
    key[15] = static_cast<uint8_t>(id);
    return key;
}

/**
 * Append every machine.servo.v1 node to `graph`. Caller must run
 * resolveSchemaDigests(graph) afterwards and merge servoProfileManifest()
 * into the catalog manifest before install.
 */
inline void appendServoSchemas(SchemaGraph& graph) {
    const auto ref = [](const SchemaNode& node) {
        return SchemaRef{node.key, computeSchemaDigest(node)};
    };
    const auto scalar = [](ServoSchemaId id, ValueType type, std::string name) {
        SchemaNode node;
        node.key = servoSchemaKey(id);
        node.kind = SchemaKind::Scalar;
        node.scalarType = type;
        node.name = std::move(name);
        return node;
    };
    const auto stringNode = [](ServoSchemaId id, uint32_t maxBytes,
                               std::string name) {
        SchemaNode node;
        node.key = servoSchemaKey(id);
        node.kind = SchemaKind::String;
        node.maxBytes = maxBytes;
        node.name = std::move(name);
        return node;
    };
    const auto dynArray = [](ServoSchemaId id, std::string name,
                             SchemaRef element, uint32_t min, uint32_t max) {
        SchemaNode node;
        node.key = servoSchemaKey(id);
        node.kind = SchemaKind::DynamicArray;
        node.name = std::move(name);
        node.element = element;
        node.minCount = min;
        node.maxCount = max;
        return node;
    };
    const auto structure = [](ServoSchemaId id, std::string name,
                              std::string description,
                              std::vector<SchemaField> fields) {
        SchemaNode node;
        node.key = servoSchemaKey(id);
        node.kind = SchemaKind::Struct;
        node.structEncoding = StructEncoding::Tagged;
        node.name = std::move(name);
        node.description = std::move(description);
        node.fields = std::move(fields);
        return node;
    };
    const auto field = [](uint32_t key, SchemaRef schema, std::string name,
                          std::string description = {},
                          FieldPresence presence = FieldPresence::Required) {
        SchemaField f;
        f.key = key;
        f.presence = presence;
        f.schema = schema;
        f.name = std::move(name);
        f.description = std::move(description);
        return f;
    };

    // ---- scalars + strings -------------------------------------------------
    SchemaNode boolN = scalar(ServoSchemaId::Bool, ValueType::Bool, "tether.servo.Bool");
    SchemaNode u8N   = scalar(ServoSchemaId::U8,   ValueType::U8,   "tether.servo.U8");
    SchemaNode u16N  = scalar(ServoSchemaId::U16,  ValueType::U16,  "tether.servo.U16");
    SchemaNode u32N  = scalar(ServoSchemaId::U32,  ValueType::U32,  "tether.servo.U32");
    SchemaNode u64N  = scalar(ServoSchemaId::U64,  ValueType::U64,  "tether.servo.U64");
    SchemaNode i32N  = scalar(ServoSchemaId::I32,  ValueType::I32,  "tether.servo.I32");
    SchemaNode f64N  = scalar(ServoSchemaId::F64,  ValueType::F64,  "tether.servo.F64");
    SchemaNode s64N  = stringNode(ServoSchemaId::String64,  64,  "tether.servo.String64");
    SchemaNode s128N = stringNode(ServoSchemaId::String128, 128, "tether.servo.String128");
    SchemaNode s512N = stringNode(ServoSchemaId::String512, 512, "tether.servo.String512");

    const auto boolR = ref(boolN);   const auto u8R = ref(u8N);
    const auto u16R = ref(u16N);     const auto u32R = ref(u32N);
    const auto u64R = ref(u64N);     const auto i32R = ref(i32N);
    const auto f64R = ref(f64N);
    const auto s64R = ref(s64N);     const auto s128R = ref(s128N);
    const auto s512R = ref(s512N);

    graph.nodes.push_back(boolN);
    graph.nodes.push_back(u8N);
    graph.nodes.push_back(u16N);
    graph.nodes.push_back(u32N);
    graph.nodes.push_back(u64N);
    graph.nodes.push_back(i32N);
    graph.nodes.push_back(f64N);
    graph.nodes.push_back(s64N);
    graph.nodes.push_back(s128N);
    graph.nodes.push_back(s512N);

    // ---- dynamic arrays ----------------------------------------------------
    SchemaNode u8Arr  = dynArray(ServoSchemaId::U8Array,     "tether.servo.U8ArrayV1",
                                 u8R, 0, 16);
    SchemaNode f64Arr = dynArray(ServoSchemaId::F64Array,    "tether.servo.F64ArrayV1",
                                 f64R, 0, 16);
    SchemaNode u64Arr = dynArray(ServoSchemaId::U64Array,    "tether.servo.U64ArrayV1",
                                 u64R, 0, 256);
    SchemaNode strArr = dynArray(ServoSchemaId::StringArray, "tether.servo.StringArrayV1",
                                 s128R, 0, 256);
    // Large f64 grid for machine.servo.heatmap.build — the shared F64Array
    // caps at 16 (per-axis vectors); a 256×256 heatmap needs ~66k cells.
    SchemaNode f64GridArr = dynArray(ServoSchemaId::F64GridArray,
                                     "tether.servo.F64GridArrayV1",
                                     f64R, 0, 70000);
    graph.nodes.push_back(u8Arr);
    graph.nodes.push_back(f64Arr);
    graph.nodes.push_back(u64Arr);
    graph.nodes.push_back(strArr);
    graph.nodes.push_back(f64GridArr);
    const auto u8ArrR = ref(u8Arr);   const auto f64ArrR = ref(f64Arr);
    const auto u64ArrR = ref(u64Arr); const auto strArrR = ref(strArr);
    const auto f64GridArrR = ref(f64GridArr);

    // ---- test catalog ------------------------------------------------------
    SchemaNode testParam = structure(
        ServoSchemaId::TestParam, "tether.servo.TestParamV1",
        "Self-describing trajectory parameter for UI form generation",
        {field(1, s64R,  "key",           "Parameter key, e.g. amplitudeMm"),
         field(2, s64R,  "label",         "Human-readable label"),
         field(3, s64R,  "unit",          "Unit suffix (mm, Hz, s, ...) or empty"),
         field(4, f64R,  "min_value",     "Inclusive lower bound"),
         field(5, f64R,  "max_value",     "Inclusive upper bound"),
         field(6, f64R,  "default_value", "Value used when the client omits it"),
         field(7, boolR, "integer_only",  "UI should render an integer control")});
    SchemaNode testParamArr = dynArray(
        ServoSchemaId::TestParamArray, "tether.servo.TestParamArrayV1",
        ref(testParam), 0, 64);
    SchemaNode paramValue = structure(
        ServoSchemaId::ParamValue, "tether.servo.ParamValueV1",
        "One validated test parameter override",
        {field(1, s64R, "key",   "Parameter key"),
         field(2, f64R, "value", "Parameter value")});
    SchemaNode paramValueArr = dynArray(
        ServoSchemaId::ParamValueArray, "tether.servo.ParamValueArrayV1",
        ref(paramValue), 0, 64);
    SchemaNode testSpec = structure(
        ServoSchemaId::TestSpec, "tether.servo.TestSpecV1",
        "Catalog entry describing one servo test kind",
        {field(1, s64R,   "kind",                 "Stable wire identifier"),
         field(2, s64R,   "name",                 "Stable identifier, unique in the catalog"),
         field(3, s128R,  "title",                "Short display title"),
         field(4, s512R,  "description",          "What the test measures"),
         field(5, u8R,    "min_axes",             "Minimum commanded axes"),
         field(6, u8R,    "max_axes",             "Maximum commanded axes"),
         field(7, boolR,  "coordinated",          "Single shared tau across axes"),
         field(8, ref(testParamArr), "params",    "Parameter specs for form generation"),
         field(9, strArrR, "recommended_plots",   "Suggested plot kinds"),
         field(10, strArrR, "recommended_metrics","Suggested metric keys")});
    SchemaNode testSpecArr = dynArray(
        ServoSchemaId::TestSpecArray, "tether.servo.TestSpecArrayV1",
        ref(testSpec), 0, 64);
    SchemaNode testConfig = structure(
        ServoSchemaId::TestConfig, "tether.servo.TestConfigV1",
        "Fully-specified servo test instance submitted by the UI",
        {field(1, s64R,       "kind",          "TestSpec name, e.g. circle"),
         field(2, u8ArrR,     "axes",          "Commanded machine axis indices (1..3)"),
         field(3, u8ArrR,     "observe_axes",  "Recorded-only axis indices"),
         field(4, f64ArrR,    "center_mm",     "Geometry center in the u,v,w frame (3 elems)"),
         field(5, ref(paramValueArr), "params", "Validated parameter overrides"),
         field(6, f64R,       "duration_sec",  "Sweep/total time for time-based tests"),
         field(7, f64R,       "sample_rate_hz","Recording rate divisor")});

    graph.nodes.push_back(testParam);
    graph.nodes.push_back(testParamArr);
    graph.nodes.push_back(paramValue);
    graph.nodes.push_back(paramValueArr);
    graph.nodes.push_back(testSpec);
    graph.nodes.push_back(testSpecArr);
    graph.nodes.push_back(testConfig);
    const auto testSpecArrR = ref(testSpecArr);

    // ---- preset sequences ---------------------------------------------------
    SchemaNode testConfigArr = dynArray(
        ServoSchemaId::TestConfigArray, "tether.servo.TestConfigArrayV1",
        ref(testConfig), 0, 32);
    SchemaNode sequence = structure(
        ServoSchemaId::Sequence, "tether.servo.SequenceV1",
        "Preset test sequence: ordered TestConfig steps the UI enqueues",
        {field(1, s128R, "name",        "Stable sequence identifier"),
         field(2, s512R, "description", "What the sequence covers"),
         field(3, ref(testConfigArr), "steps", "Ordered test configs")});
    SchemaNode sequenceArr = dynArray(
        ServoSchemaId::SequenceArray, "tether.servo.SequenceArrayV1",
        ref(sequence), 0, 16);
    graph.nodes.push_back(testConfigArr);
    graph.nodes.push_back(sequence);
    graph.nodes.push_back(sequenceArr);

    // ---- capabilities -------------------------------------------------------
    SchemaNode capabilities = structure(
        ServoSchemaId::Capabilities, "tether.servo.CapabilitiesV1",
        "Static discovery: axis count, schema version, available tests",
        {field(1, u8R,   "axis_count",      "Configured servo axis count"),
         field(2, u32R,  "schema_version",  "machine.servo.v1 schema version"),
         field(3, strArrR, "axis_names",    "Axis names in rig order"),
         field(4, strArrR, "test_kind_names","Catalog kind identifiers"),
         field(5, s64R,   "data_dir",       "Run-store directory")});

    // ---- validation / execution --------------------------------------------
    SchemaNode validation = structure(
        ServoSchemaId::ValidationReport, "tether.servo.ValidationReportV1",
        "Dry-run result: trajectory feasibility + predicted peaks",
        {field(1, boolR,  "ok",                   "True when the config may be armed"),
         field(2, strArrR, "violations",           "Human-readable rejection reasons"),
         field(3, f64R,  "peak_vel_mm_per_sec",    "Predicted peak axis velocity"),
         field(4, f64R,  "peak_accel_mm_per_sec2","Predicted peak axis acceleration"),
         field(5, f64R,  "duration_sec",           "Trajectory duration"),
         field(6, u64R,  "est_samples",            "Estimated recorded sample count")});

    SchemaNode execStatus = structure(
        ServoSchemaId::ExecStatus, "tether.servo.ExecStatusV1",
        "Live executor snapshot (polled via machine.servo.status)",
        {field(1, s64R,   "state",               "idle|armed|running|paused_user|stall_frozen|completing|completed|aborted|faulted"),
         field(2, u64R,   "run_id",              "Active run id, 0 when idle"),
         field(3, f64R,   "tau_sec",             "Trajectory time [s]"),
         field(4, f64R,   "duration_sec",        "Trajectory duration [s]"),
         field(5, f64R,   "speed_override",      "Live speed factor"),
         field(6, u8ArrR, "stalled",             "Per-axis stall flags (0/1)"),
         field(7, u8ArrR, "frozen",              "Per-axis tau-frozen flags"),
         field(8, f64ArrR,"torque_limit_percent","Per-axis applied torque limits [%]"),
         field(9, s128R,  "end_reason",          "Terminal reason, empty while live"),
         field(10, u64R,  "sample_count",        "Samples recorded for the active run")});

    graph.nodes.push_back(capabilities);
    graph.nodes.push_back(validation);
    graph.nodes.push_back(execStatus);
    const auto capabilitiesR = ref(capabilities);
    const auto validationR = ref(validation);
    const auto execStatusR = ref(execStatus);

    // ---- run records ---------------------------------------------------------
    SchemaNode runListEntry = structure(
        ServoSchemaId::RunListEntry, "tether.servo.RunListEntryV1",
        "Summary row for one persisted run",
        {field(1, u64R,   "run_id",       "Run identifier"),
         field(2, u64R,   "started_us",   "Start timestamp (steady clock us)"),
         field(3, u64R,   "ended_us",     "End timestamp, 0 while live"),
         field(4, s64R,   "end_state",    "completed|aborted_user|aborted_stall|aborted_lag|faulted|interrupted|none"),
         field(5, s128R,  "test_name",    "Test kind name"),
         field(6, u8R,    "axis_count",   "Commanded axis count"),
         field(7, u64R,   "sample_count", "Recorded sample rows"),
         field(8, u64R,   "total_bytes",  "On-disk footprint"),
         field(9, boolR,  "pinned",       "Exempt from retention eviction"),
         field(10, boolR, "partial",      "Metrics computed on incomplete data")});
    SchemaNode runListEntryArr = dynArray(
        ServoSchemaId::RunListEntryArray, "tether.servo.RunListEntryArrayV1",
        ref(runListEntry), 0, 1024);
    SchemaNode runList = structure(
        ServoSchemaId::RunList, "tether.servo.RunListV1",
        "Persisted run listing, newest first",
        {field(1, ref(runListEntryArr), "entries", "Run summaries")});

    SchemaNode scalarMetric = structure(
        ServoSchemaId::ScalarMetric, "tether.servo.ScalarMetricV1",
        "One numeric run metric",
        {field(1, s128R, "key",   "Metric key, e.g. axis0.lagRmsMm"),
         field(2, f64R,  "value", "Metric value")});
    SchemaNode scalarMetricArr = dynArray(
        ServoSchemaId::ScalarMetricArray, "tether.servo.ScalarMetricArrayV1",
        ref(scalarMetric), 0, 512);
    SchemaNode textMetric = structure(
        ServoSchemaId::TextMetric, "tether.servo.TextMetricV1",
        "One textual run metric",
        {field(1, s128R, "key",   "Metric key"),
         field(2, s512R, "value", "Metric text")});
    SchemaNode textMetricArr = dynArray(
        ServoSchemaId::TextMetricArray, "tether.servo.TextMetricArrayV1",
        ref(textMetric), 0, 512);
    SchemaNode runEvent = structure(
        ServoSchemaId::RunEvent, "tether.servo.RunEventV1",
        "Run journal entry (arm, start, stall freeze, abort, seal)",
        {field(1, u64R,   "timestamp_us", "Event time (steady clock us)"),
         field(2, s64R,   "kind",         "Event kind"),
         field(3, s512R,  "detail",       "Human-readable detail")});
    SchemaNode runEventArr = dynArray(
        ServoSchemaId::RunEventArray, "tether.servo.RunEventArrayV1",
        ref(runEvent), 0, 4096);

    graph.nodes.push_back(runListEntry);
    graph.nodes.push_back(runListEntryArr);
    graph.nodes.push_back(runList);
    graph.nodes.push_back(scalarMetric);
    graph.nodes.push_back(scalarMetricArr);
    graph.nodes.push_back(textMetric);
    graph.nodes.push_back(textMetricArr);
    graph.nodes.push_back(runEvent);
    graph.nodes.push_back(runEventArr);
    const auto runListEntryArrR = ref(runListEntryArr);
    const auto scalarMetricArrR = ref(scalarMetricArr);
    const auto textMetricArrR = ref(textMetricArr);
    const auto runEventArrR = ref(runEventArr);

    // ---- axes ------------------------------------------------------------------
    SchemaNode scaling = structure(
        ServoSchemaId::ScalingConfig, "tether.servo.ScalingConfigV1",
        "Per-axis mechanical scaling (gear ratios, units)",
        {field(1, f64R, "mm_per_revolution",     "mm of travel per motor revolution"),
         field(2, f64R, "counts_per_revolution", "Encoder counts per motor revolution"),
         field(3, f64R, "gear_ratio",            "Motor revs per output rev"),
         field(4, i32R, "direction",             "+1 or -1"),
         field(5, f64R, "counts_per_mm",         "Derived: drive counts per machine mm")});
    SchemaNode limits = structure(
        ServoSchemaId::LimitsConfig, "tether.servo.LimitsConfigV1",
        "Per-axis hard motion limits (the safety envelope)",
        {field(1, f64R,  "min_position_mm",              "Workspace floor [mm]"),
         field(2, f64R,  "max_position_mm",              "Workspace ceiling [mm]"),
         field(3, f64R,  "max_velocity_mm_per_sec",      "Velocity ceiling [mm/s]"),
         field(4, f64R,  "max_acceleration_mm_per_sec2", "Acceleration ceiling [mm/s^2]"),
         field(5, f64R,  "max_torque_percent",           "Absolute torque ceiling [%]"),
         field(6, f64R,  "following_error_abort_mm",     "Abort when |lag| exceeds [mm]"),
         field(7, f64R,  "stall_torque_fraction",        "Saturation fraction of applied limit"),
         field(8, f64R,  "stall_velocity_eps_mm_per_sec","Not-moving velocity epsilon [mm/s]"),
         field(9, f64R,  "stall_pause_after_ms",         "Sustained stall before tau freeze [ms]"),
         field(10, f64R, "stall_abort_after_ms",         "Cumulative stall before abort [ms]")});
    SchemaNode feedback = structure(
        ServoSchemaId::AxisFeedback, "tether.servo.AxisFeedbackV1",
        "Instantaneous axis feedback snapshot",
        {field(1, f64R,  "position_mm",         "Actual position [mm]"),
         field(2, f64R,  "velocity_mm_per_sec", "Actual velocity [mm/s]"),
         field(3, f64R,  "torque_percent",      "Torque, % of rated, signed"),
         field(4, boolR, "enabled",             "Operation enabled"),
         field(5, boolR, "faulted",             "Drive fault active"),
         field(6, u16R,  "statusword_raw",      "Raw CiA 402 statusword")});
    SchemaNode axisInfo = structure(
        ServoSchemaId::AxisInfo, "tether.servo.AxisInfoV1",
        "One servo axis: identity + scaling + limits + live feedback",
        {field(1, s64R, "name",     "Axis name"),
         field(2, ref(scaling),  "scaling",  "Mechanical scaling"),
         field(3, ref(limits),   "limits",   "Hard limits"),
         field(4, ref(feedback), "feedback", "Live feedback")});
    SchemaNode axisInfoArr = dynArray(
        ServoSchemaId::AxisInfoArray, "tether.servo.AxisInfoArrayV1",
        ref(axisInfo), 0, 8);
    SchemaNode axesResult = structure(
        ServoSchemaId::AxesResult, "tether.servo.AxesResultV1",
        "All configured servo axes",
        {field(1, ref(axisInfoArr), "axes", "Per-axis info")});

    SchemaNode optScaling = SchemaNode{};
    optScaling.key = servoSchemaKey(ServoSchemaId::OptionalScaling);
    optScaling.kind = SchemaKind::Optional;
    optScaling.name = "tether.servo.OptionalScalingV1";
    optScaling.element = ref(scaling);
    SchemaNode optLimits = SchemaNode{};
    optLimits.key = servoSchemaKey(ServoSchemaId::OptionalLimits);
    optLimits.kind = SchemaKind::Optional;
    optLimits.name = "tether.servo.OptionalLimitsV1";
    optLimits.element = ref(limits);
    SchemaNode axesConfigureReq = structure(
        ServoSchemaId::AxesConfigureRequest, "tether.servo.AxesConfigureRequestV1",
        "Update scaling and/or limits for one axis",
        {field(1, u8R, "axis", "Axis index"),
         field(2, ref(optScaling), "scaling", "New scaling, when present",
               FieldPresence::Optional),
         field(3, ref(optLimits), "limits", "New limits, when present",
               FieldPresence::Optional)});
    SchemaNode axesConfigureRes = structure(
        ServoSchemaId::AxesConfigureResult, "tether.servo.AxesConfigureResultV1",
        "Result of an axes.configure request",
        {field(1, boolR,  "applied", "True when the update took effect"),
         field(2, strArrR, "errors", "Validation or rig errors")});

    graph.nodes.push_back(scaling);
    graph.nodes.push_back(limits);
    graph.nodes.push_back(feedback);
    graph.nodes.push_back(axisInfo);
    graph.nodes.push_back(axisInfoArr);
    graph.nodes.push_back(axesResult);
    graph.nodes.push_back(optScaling);
    graph.nodes.push_back(optLimits);
    graph.nodes.push_back(axesConfigureReq);
    graph.nodes.push_back(axesConfigureRes);
    const auto axesResultR = ref(axesResult);
    const auto axesConfigureReqR = ref(axesConfigureReq);
    const auto axesConfigureResR = ref(axesConfigureRes);

    // ---- control ---------------------------------------------------------------
    SchemaNode controlResult = structure(
        ServoSchemaId::ControlResult, "tether.servo.ControlResultV1",
        "Result of a servo control verb (arm/start/pause/resume/abort/override)",
        {field(1, boolR,  "ok",      "Whether the verb was accepted"),
         field(2, u64R,  "run_id",   "Active run id"),
         field(3, s64R,  "state",    "Executor state after the call"),
         field(4, s512R, "message",  "Human-readable detail or error"),
         field(5, f64R,  "applied_value", "Applied numeric value for set-verbs (override factor, torque %, pinned flag as 0/1)")});

    SchemaNode storagePolicy = structure(
        ServoSchemaId::StoragePolicy, "tether.servo.StoragePolicyV1",
        "Run-store retention policy and usage",
        {field(1, u64R, "max_runs",        "Maximum retained runs"),
         field(2, u64R, "max_total_bytes", "Total .hdr+.bin byte budget"),
         field(3, u32R, "max_age_days",    "Age limit for unpinned runs"),
         field(4, u64R, "used_bytes",      "Current on-disk footprint"),
         field(5, u64R, "run_count",       "Retained run count")});
    SchemaNode storageStatus = structure(
        ServoSchemaId::StorageStatus, "tether.servo.StorageStatusV1",
        "Run-store status and policy",
        {field(1, s512R, "data_dir", "Storage directory"),
         field(2, ref(storagePolicy), "policy", "Effective policy + usage"),
         field(3, u64R, "used_bytes", "Total on-disk bytes"),
         field(4, u64R, "run_count",  "Retained runs")});

    SchemaNode compareRow = structure(
        ServoSchemaId::CompareRow, "tether.servo.CompareRowV1",
        "Metric values for one run, aligned to metric_keys",
        {field(1, u64R,    "run_id", "Run identifier"),
         field(2, f64ArrR, "values", "Metric values in metric_keys order")});
    SchemaNode compareRowArr = dynArray(
        ServoSchemaId::CompareRowArray, "tether.servo.CompareRowArrayV1",
        ref(compareRow), 0, 64);
    SchemaNode compareRequest = structure(
        ServoSchemaId::CompareRequest, "tether.servo.CompareRequestV1",
        "Run ids to compare",
        {field(1, u64ArrR, "run_ids", "Run identifiers (2..16)")});
    SchemaNode compareResult = structure(
        ServoSchemaId::CompareResult, "tether.servo.CompareResultV1",
        "Server-side metric comparison across runs",
        {field(1, strArrR, "metric_keys", "Union of scalar metric keys"),
         field(2, u64ArrR, "run_ids",     "Compared run ids"),
         field(3, ref(compareRowArr), "rows", "Per-run metric rows")});

    graph.nodes.push_back(controlResult);
    graph.nodes.push_back(storagePolicy);
    graph.nodes.push_back(storageStatus);
    graph.nodes.push_back(compareRow);
    graph.nodes.push_back(compareRowArr);
    graph.nodes.push_back(compareRequest);
    graph.nodes.push_back(compareResult);
    const auto controlResultR = ref(controlResult);
    const auto storageStatusR = ref(storageStatus);
    const auto compareResultR = ref(compareResult);

    // ---- run export / info ------------------------------------------------------
    SchemaNode chunkBytes;
    chunkBytes.key = servoSchemaKey(ServoSchemaId::ChunkBytes);
    chunkBytes.kind = SchemaKind::Bytes;
    chunkBytes.maxBytes = 4u * 1024u * 1024u;
    chunkBytes.name = "tether.servo.RunSampleChunkV1";
    chunkBytes.description =
        "Raw fixed-stride RunSample rows; byte-identical to run-<id>.bin payload";

    SchemaNode runExport = structure(
        ServoSchemaId::RunExport, "tether.servo.RunExportV1",
        "One chunk of fixed-stride run samples",
        {field(1, ref(chunkBytes), "chunk",       "Raw RunSample rows"),
         field(2, u64R, "next_cursor",  "Row offset for the next chunk"),
         field(3, u64R, "total_rows",   "Total sample rows in the run"),
         field(4, boolR, "done",         "True on the final chunk")});

    SchemaNode runInfo = structure(
        ServoSchemaId::RunInfo, "tether.servo.RunInfoV1",
        "Full run record minus the sample rows (see machine.servo.run.export)",
        {field(1, u64R,   "run_id",                   "Run identifier"),
         field(2, u64R,   "started_us",               "Start timestamp"),
         field(3, u64R,   "ended_us",                 "End timestamp"),
         field(4, s64R,   "end_state",                "Terminal state name"),
         field(5, boolR,  "pinned",                   "Retention-exempt"),
         field(6, boolR,  "partial",                  "Incomplete/interrupted run"),
         field(7, boolR,  "sealed",                   "Metrics finalized"),
         field(8, ref(testConfig), "config",          "Test configuration"),
         field(9, f64R,   "speed_override_final",     "Final speed factor"),
         field(10, f64ArrR, "torque_limit_percent_per_axis", "Applied limits [%]"),
         field(11, u64R,  "sample_count",             "Recorded rows"),
         field(12, scalarMetricArrR, "metric_scalars", "Numeric metrics"),
         field(13, textMetricArrR,   "metric_texts",   "Textual metrics"),
         field(14, runEventArrR,     "events",         "Run journal")});

    SchemaNode traceSample = structure(
        ServoSchemaId::TraceSample, "tether.servo.TraceSampleV1",
        "One live trace row (ideal vs actual, per axis)",
        {field(1, u64R,   "timestamp_us",         "Sample time"),
         field(2, f64R,   "tau_sec",              "Trajectory time [s]"),
         field(3, u8R,    "stall_mask",           "Bit i: axis i stalled"),
         field(4, u8R,    "freeze_mask",          "Bit i: axis i frozen"),
         field(5, f64ArrR, "ideal_pos_mm",        "Ideal positions (NaN = unused)"),
         field(6, f64ArrR, "actual_pos_mm",       "Actual positions"),
         field(7, f64ArrR, "actual_vel_mm_per_sec","Actual velocities"),
         field(8, f64ArrR, "torque_percent",      "Torques [%]"),
         field(9, f64ArrR, "lag_mm",              "Position lag [mm]")});
    SchemaNode traceSampleArr = dynArray(
        ServoSchemaId::TraceSampleArray, "tether.servo.TraceSampleArrayV1",
        ref(traceSample), 0, 512);

    SchemaNode tuneReport = structure(
        ServoSchemaId::TuneReport, "tether.servo.TuneReportV1",
        "Server-side system identification over one axis of a sealed run",
        {field(1, u64R, "run_id",   "Run identifier"),
         field(2, u64R, "axis",     "Machine axis index"),
         field(3, scalarMetricArrR, "scalars", "Numeric identification metrics"),
         field(4, textMetricArrR,   "texts",   "Model names, diagnosis, recommendations")});

    // Workspace performance heatmap: aggregate sealed-run samples into a
    // 2-D grid over a coordinate plane (XY/XZ/YZ).
    SchemaNode heatmapRequest = structure(
        ServoSchemaId::HeatmapRequest, "tether.servo.HeatmapRequestV1",
        "Runs + plane + metric for machine.servo.heatmap.build",
        {field(1, u64ArrR, "run_ids",       "Run identifiers (empty = all retained)"),
         field(2, u64R,    "plane",         "0=XY 1=XZ 2=YZ"),
         field(3, u64R,    "metric",        "0=mean tracking error [mm] 1=max tracking error [mm] 2=achieved speed [mm/s]"),
         field(4, f64R,    "resolution_mm", "Grid cell size [mm] (0 = default)"),
         field(5, u64R,    "max_samples",   "Per-run sample cap (0 = default)")});
    SchemaNode heatmapGrid = structure(
        ServoSchemaId::HeatmapGrid, "tether.servo.HeatmapGridV1",
        "Row-major 2-D performance grid; NaN cells had too few samples",
        {field(1, u64R,    "plane",        "Plane used (echoes request)"),
         field(2, u64R,    "metric",       "Metric used (echoes request)"),
         field(3, u64R,    "rows",         "Grid rows (v axis)"),
         field(4, u64R,    "cols",         "Grid cols (u axis)"),
         field(5, f64R,    "min_u",        "u-axis lower bound [mm]"),
         field(6, f64R,    "max_u",        "u-axis upper bound [mm]"),
         field(7, f64R,    "min_v",        "v-axis lower bound [mm]"),
         field(8, f64R,    "max_v",        "v-axis upper bound [mm]"),
         field(9, f64GridArrR, "values",   "Row-major cell values, NaN = unsampled"),
         field(10, u64R,   "samples_used", "Total samples aggregated"),
         field(11, u64R,   "cells_valid",  "Cells meeting the sample threshold"),
         field(12, u64R,   "run_count",    "Runs aggregated")});

    graph.nodes.push_back(chunkBytes);
    graph.nodes.push_back(runExport);
    graph.nodes.push_back(runInfo);
    graph.nodes.push_back(traceSample);
    graph.nodes.push_back(traceSampleArr);
    graph.nodes.push_back(tuneReport);
    graph.nodes.push_back(heatmapRequest);
    graph.nodes.push_back(heatmapGrid);
}

/**
 * Manifest entries for every servo node (key[0] == 'S'), in declaration
 * order. Merge with machineProfileManifest() before catalog.install().
 */
inline std::vector<SchemaManifestEntry> servoProfileManifest(
    const SchemaGraph& graph) {
    std::vector<SchemaManifestEntry> manifest;
    for (const auto& node : graph.nodes) {
        if (node.key[0] == static_cast<uint8_t>('S') && node.key[15] != 0) {
            manifest.push_back({SchemaRef{node.key, computeSchemaDigest(node)},
                                node.revision});
        }
    }
    return manifest;
}

} // namespace tether::io::servo
