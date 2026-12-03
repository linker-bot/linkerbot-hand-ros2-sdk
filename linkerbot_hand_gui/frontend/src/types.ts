export type Reading = number | null;
export interface Meta {
  collected_at: { sec: number; nanosec: number };
  sequence: string; connection_generation: string; age_s: number | null;
  valid: boolean; stale: boolean; origin: number; within_declared_range: boolean;
}
export interface Range { minimum: number; maximum: number; integer_only: boolean; has_step: boolean; step: number; unit: string }
export interface Joint {
  index: number; name: string; motion_type: string; raw_angle_range: Range;
  percent_mapping: { supported: boolean; raw_at_zero: number; raw_at_hundred: number };
}
export interface Capabilities {
  operations?: { enable?: boolean; disable?: boolean };
  revision: string;
  identity: { model: string; side: string; verified: boolean; reported_side: string; has_reported_side: boolean; protocol_name: string; sensor_variant: string; serial_number: string; firmware?: string; mechanical_revision?: string };
  joints: Joint[];
  commands: { semantic: string; channel_names: string[]; raw_ranges: Range[] }[];
  telemetry: { semantic: string; raw_unit: string; stale_after_s: number; payload_projection: string }[];
  transport: { kind: string; addressing_note: string };
  firmware_unsupported_telemetry: string[];
}
export interface AngleData {
  meta: Meta; joint_names: string[]; raw: Reading[]; percent: Reading[]; percent_valid: boolean[];
  physical_rad: Reading[]; physical_rad_valid: boolean[];
}
export interface Matrix { finger_name: string; rows: number; columns: number; raw: Reading[]; has_online: boolean; online: boolean }
export interface TactileField { semantic: string; data_type: string; element_count: number; component_count: number; values: Reading[] }
export interface Sensor {
  finger_name: string; selected_sensor: number; available: boolean; sensor_type: string;
  descriptor: string; data_unit: string; data_range?: number; requested_rows: number; requested_columns: number;
  rectangle_fill?: boolean; maximum_rows: number; maximum_columns: number; fields: TactileField[];
}
export interface ForceSensor { component_count?: number; sensor_name: string; present: boolean; raw: Reading[]; valid_values: boolean[]; unit: string }
export interface Payload {
  meta: Meta; fingers?: Matrix[]; sensors?: Sensor[] | ForceSensor[];
  raw_unit?: string; raw?: Reading[]; channel_names?: string[];
}
export interface Stream<T = Payload> { data: T; age_s: number | null; stale: boolean; query_disabled?: boolean }
export interface Model {
  available: boolean; reason?: string; urdf_url?: string; revision?: string;
  binding?: { index: number; joint: string; lower: number; upper: number; raw_minimum?: number; raw_maximum?: number }[];
  tactile_links?: Record<string, string>; pose_note?: string; tactile_note?: string;
}
export interface CommandStatus {
  user_sequence: string; command_id: string; client_id: string; stage: number;
  error_message: string; error_code: string; sent_frames: number;
}
export interface Device {
  tactile_history?: import("./trends").Trace[]; diagnostics?: { source?: string; age_s?: number; values?: Record<string, unknown>; message?: string };
  detail?: boolean; id: string; epoch: string; generation: string | null; ready: boolean; paused: boolean; busy: boolean;
  capabilities: Capabilities | null; model: Model;
  target: number[] | null;
  connection: { transport?: Record<string, unknown>; protocol?: string; angles_hz?: number; force_hz?: number; [key: string]: unknown };
  streams: Record<string, Stream> & { angles?: Stream<AngleData> };
  history: { meta: Meta; raw: Reading[] }[]; history_overwritten: number; statuses: CommandStatus[];
}
export interface Region {
  yuanChuPoints?: boolean; sensorType?: string; dataType?: string; sensorRange?: number; sensorUnit?: string;
  finger: string; label: string; field: string; source: string; values: Reading[]; rows: number; columns: number;
  valid: boolean; stale: boolean; unit: string; meta: Meta; note: string;
}

export interface Runtime { backend: string; state: string; error?: string; diagnostics: string[] }
