export type Reading = number | null;
export interface Meta {
  collected_at: { sec: number; nanosec: number };
  sequence: string; connection_generation: string;
}
export interface Range { minimum: number; maximum: number; integer_only: boolean; has_step: boolean; step: number }
export interface Joint {
  index: number; name: string; raw_angle_range: Range;
  percent_mapping: { supported: boolean; raw_at_zero: number; raw_at_hundred: number };
}
export interface DeviceDescription {
  connection_generation: string; verified: boolean; model: string; side: string;
  protocol: string; transport: string; angle_command_feedback: boolean;
  actions: string[]; joints: Joint[];
  pose_unavailable?: string;
  tactile_state?: string;
  streams: { semantic: string; stale_after_s: number }[];
  sensors: SensorLayout[];
}
export interface DeviceInfo {
  product_code?: string; protocol_version?: string;
  serial_number: string; sensor_variant: string; reported_side: string;
  firmware_version?: { text: string }; mechanical_version?: { text: string };
}
export interface AngleData {
  meta: Meta; raw: Reading[]; unit?: string;
}
export interface ForceSensor { raw: Reading[] }
export interface TactileFieldLayout { semantic: string; encoding: string; unit: string; element_count: number; component_count: number; rows: number; columns: number }
export interface JointFault { joint_name: string; codes: string[]; descriptions: string[] }
export interface Payload {
  meta: Meta; header?: { stamp: Meta["collected_at"]; frame_id: string };
  unit?: string; units?: string[]; rows?: number; cols?: number; layout?: number[]; sensors?: ForceSensor[];
  raw?: Reading[]; position?: Reading[]; joints?: JointFault[];
  detection_times?: Reading[]; thresholds?: Reading[]; hold_currents?: Reading[];
  detection_times_unit?: string; thresholds_unit?: string; hold_currents_unit?: string;
}
export interface Stream<T = Payload> { data: T; age_s: number | null; stale: boolean; query_disabled?: boolean }
export interface Model {
  available: boolean; asset?: string; reason?: string; urdf_url?: string; revision?: string;
  binding?: { index: number; joint: string; lower: number; upper: number; raw_minimum?: number; raw_maximum?: number }[];
  tactile_links?: Record<string, string>; pose_note?: string; tactile_note?: string;
}
export interface CommandStatus {
  user_sequence: string; command_id: string; client_id: string; stage: number;
  error_message: string; error_code: string; sent_frames: number;
}
export interface Device {
  interfaces?: { services: string[]; topics: string[]; writers: Record<string, Range[]>; channels: Record<string, string[]> };
  faults?: { level?: number; message?: string; values?: Record<string,string>; age_s?: number };
  tactile_history?: import("./trends").Trace[];
  diagnostics?: {
    source?: string; age_s?: number; values?: Record<string, unknown>; message?: string;
    angle_rates?: { dispatch_hz?: number; feedback_hz?: number; read_hz?: number };
  };
  detail?: boolean; id: string; epoch: string; generation: string | null; ready: boolean; paused: boolean; busy: boolean;
  description: DeviceDescription | null; device_info?: DeviceInfo | null; model: Model;
  target: number[] | null;
  manual_ready?: boolean;
  initial_angles?: number[] | null;
  connection: { transport?: Record<string, unknown>; protocol?: string; angles_hz?: number; force_hz?: number; [key: string]: unknown };
  streams: Record<string, Stream> & { angles?: Stream<AngleData> };
  history: { meta: Meta; raw: Reading[] }[]; history_overwritten: number; statuses: CommandStatus[];
}
export interface Region {
  layout?: number[]; componentCount?: number; vectorMagnitude?: boolean; yuanChuPoints?: boolean; sensorType?: string; dataType?: string; sensorRange?: number; sensorUnit?: string;
  finger: string; label: string; field: string; source: string; values: Reading[]; rows: number; columns: number;
  valid: boolean; stale: boolean; unit: string; meta: Meta; note: string;
}

export interface Runtime { backend: string; state: string; error?: string; diagnostics: string[] }
export interface Result {
  ok: boolean; error?: string; values?: number[]; user_sequence?: string; request_id: number;
  can?: import('./CANSettings').CANState; response?: Record<string, unknown>;
}
export type Send = (device: Device, action: string, fields?: Record<string, unknown>) => Promise<Result>;

export interface SensorLayout { sensor_name: string; sensor_type: string; data_range: number; data_unit: string; rows?: number; columns?: number; layout?: number[]; fields: TactileFieldLayout[] }
