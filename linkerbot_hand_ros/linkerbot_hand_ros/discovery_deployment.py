"""Discovery selection, stable deployment bindings and atomic YAML export."""

from __future__ import annotations

import os
import shlex
import stat
import tempfile
from collections.abc import Callable, Mapping
from dataclasses import dataclass, fields, replace
from itertools import count
from pathlib import Path

import yaml
from linkerbot_hand import HandError, HandSide, TransportKind, ValidationError
from linkerbot_hand.capabilities.registry import get_declared_capabilities
from linkerbot_hand.capabilities.types import DeviceCapabilities
from linkerbot_hand.discovery import (
    DiscoveryAddress,
    DiscoveryCandidate,
    DiscoveryConfig,
    DiscoveryFailure,
    DiscoveryReport,
    DiscoveryStatus,
    IncompleteIdentityError,
    MiniCANFDDiscoveryConfig,
    NoHandFoundError,
    discover_hands,
)
from rclpy.exceptions import InvalidNamespaceException
from rclpy.validate_namespace import validate_namespace

from .discovery_config import (
    discovery_settings,
    load_yaml,
    mapping,
    parse_discovery_config,
)
from .discovery_diagnostics import (
    candidate_context,
    candidate_summary,
    exception_details,
    exception_summary,
    failure_context,
    failure_summary,
    no_candidates_summary,
)
from .driver_config import IDENTITY_PARAMETERS, read_driver_configuration
from .parameter_updates import PARAMETER_DEFAULTS

SCHEMA = "linkerbot_hand_ros.discovery"
RUNTIME_PARAMETERS = set(PARAMETER_DEFAULTS).difference(IDENTITY_PARAMETERS)
MATCH_REQUIRED = {"backend", "channel", "model", "side", "wire_protocol", "address"}
MATCH_OPTIONAL = {"reported_side", "serial_number", "product_code", "sensor_variant"}


@dataclass(frozen=True, slots=True)
class HandBinding:
    namespace: str
    match: dict
    parameters: dict


@dataclass(frozen=True, slots=True)
class Deployment:
    discovery: DiscoveryConfig
    hands: tuple[HandBinding, ...]
    autostart: bool


@dataclass(frozen=True, slots=True)
class SelectedHand:
    binding: HandBinding
    candidate: DiscoveryCandidate


def normalize_namespace(value: str, *, allow_root: bool = False) -> str:
    if not isinstance(value, str):
        raise ValidationError("namespace must be a string")
    result = "/" + value.strip().strip("/")
    try:
        validate_namespace(result)
    except InvalidNamespaceException as error:
        raise ValidationError(str(error)) from error
    if result == "/" and not allow_root:
        raise ValidationError("root namespace requires a single hand")
    return result


def runtime_parameters(
    model: str,
    side: str,
    values: object,
    *,
    capabilities: DeviceCapabilities | None = None,
) -> dict:
    supplied = mapping(values, RUNTIME_PARAMETERS, "hand parameters")
    parameters = {
        name: value
        for name, value in PARAMETER_DEFAULTS.items()
        if name in RUNTIME_PARAMETERS
    }
    for name, value in supplied.items():
        default = parameters[name]
        if type(default) is float and type(value) in (int, float):
            value = float(value)
        if type(value) is not type(default):
            raise ValidationError(f"{name} must be {type(default).__name__}")
        parameters[name] = value
    caps = capabilities or get_declared_capabilities(
        model, side=None if side == "not_applicable" else side
    )
    all_parameters = {
        **{name: PARAMETER_DEFAULTS[name] for name in IDENTITY_PARAMETERS},
        **parameters,
        "model": model,
        "side": "" if caps.side is HandSide.NOT_APPLICABLE else caps.side.value,
        "transport_json": "",
    }
    read_driver_configuration(all_parameters.__getitem__, discovered_capabilities=caps)
    return parameters


def _missing_hop_side(candidate: DiscoveryCandidate) -> bool:
    """Offer only a side override; the SDK opens the original pinned candidate."""
    return (
        candidate.status is DiscoveryStatus.PARTIAL
        and candidate.model is not None
        and candidate.address.scheme in {"hop_endpoint", "o30_hop_endpoint"}
        and candidate.side is None
        and candidate.reported_side is None
        and {problem.code for problem in candidate.problems} == {"missing_side"}
    )


def candidate_match(candidate: DiscoveryCandidate, *, side: str | None = None) -> dict:
    result = {
        "backend": candidate.channel.provider,
        "channel": candidate.channel.name,
        "model": candidate.model,
        "side": candidate.side.value if candidate.side is not None else side,
        "wire_protocol": candidate.wire_protocol.value,
        "address": {
            f.name: getattr(candidate.address, f.name)
            for f in fields(candidate.address)
        },
    }
    if candidate.reported_side is not None:
        result["reported_side"] = candidate.reported_side.value
    for name in ("serial_number", "product_code", "sensor_variant"):
        value = getattr(candidate.identity, name)
        if value is not None:
            result[name] = value
    return result


def _validate_match(value: object) -> dict:
    match = mapping(value, MATCH_REQUIRED | MATCH_OPTIONAL, "hand match")
    if not MATCH_REQUIRED.issubset(match):
        raise ValidationError("hand match is missing endpoint/identity fields")
    if match["backend"] not in {"socketcan", "pcan", "slcan", "minicanfd", "rs485"}:
        raise ValidationError("unsupported discovery backend")
    for name in {"channel", "model", "side", "wire_protocol"} | (
        set(match) & MATCH_OPTIONAL
    ):
        if not isinstance(match[name], str) or not match[name]:
            raise ValidationError(f"match.{name} must be a non-empty string")
    side = HandSide(match["side"])
    capabilities = get_declared_capabilities(
        match["model"], side=None if side is HandSide.NOT_APPLICABLE else side
    )
    match["model"] = capabilities.model
    wire = TransportKind(match["wire_protocol"])
    if wire not in {TransportKind.CAN, TransportKind.CAN_FD, TransportKind.RS485}:
        raise ValidationError("wire_protocol must be can, can_fd or rs485")
    if "reported_side" in match and HandSide(match["reported_side"]) not in {
        HandSide.LEFT,
        HandSide.RIGHT,
    }:
        raise ValidationError("reported_side must be left or right")
    address = mapping(
        match["address"], {f.name for f in fields(DiscoveryAddress)}, "address"
    )
    resolved_address = DiscoveryAddress(**address)
    if (wire is TransportKind.RS485) != (resolved_address.scheme == "modbus_rtu") or (
        wire is TransportKind.RS485
    ) != (match["backend"] == "rs485"):
        raise ValidationError(
            "RS485 binding requires a Modbus address and rs485 backend"
        )
    match["address"] = {
        f.name: getattr(resolved_address, f.name) for f in fields(resolved_address)
    }
    return match


def load_deployment(path: str | Path) -> Deployment:
    path = Path(path).expanduser().resolve()
    try:
        return _load_deployment(path)
    except (ValidationError, TypeError, ValueError) as error:
        raise ValidationError(f"deployment_config={path}: {error}") from error


def _load_deployment(path: Path) -> Deployment:
    document = mapping(
        load_yaml(path),
        {"schema", "version", "discovery", "hands", "autostart"},
        "deployment",
    )
    if (
        document.get("schema") != SCHEMA
        or type(document.get("version")) is not int
        or document["version"] != 1
    ):
        raise ValidationError("unsupported discovery deployment schema/version")
    autostart = document.get("autostart", True)
    if type(autostart) is not bool:
        raise ValidationError("autostart must be bool")
    values = document.get("hands")
    if not isinstance(values, list) or not values:
        raise ValidationError("hands must be a non-empty list")
    hands = []
    namespaces = set()
    endpoints = set()
    for index, value in enumerate(values):
        try:
            hand = mapping(value, {"namespace", "match", "parameters"}, "hand")
            namespace = normalize_namespace(
                hand.get("namespace"), allow_root=len(values) == 1
            )
            match = _validate_match(hand.get("match"))
            endpoint = (match["backend"], match["channel"])
            if match["wire_protocol"] == "rs485":
                endpoint = (*endpoint, match["address"]["request_id"])
            if namespace in namespaces or endpoint in endpoints:
                raise ValidationError(
                    "duplicate namespace or physical channel in deployment"
                )
            namespaces.add(namespace)
            endpoints.add(endpoint)
            hands.append(
                HandBinding(
                    namespace,
                    match,
                    runtime_parameters(
                        match["model"],
                        match["side"],
                        hand.get("parameters", {}),
                        capabilities=get_declared_capabilities(
                            match["model"],
                            side=None
                            if match["side"] == "not_applicable"
                            else match["side"],
                            protocol=_discovery_protocol(
                                match["wire_protocol"], match["address"]["scheme"]
                            ),
                            transport_kind=match["wire_protocol"],
                        ),
                    ),
                )
            )
        except (ValidationError, TypeError, ValueError) as error:
            role = value.get("namespace") if isinstance(value, dict) else None
            raise ValidationError(
                f"hands[{index}] namespace={role!r}: {error}"
            ) from error
    return Deployment(
        parse_discovery_config(document.get("discovery", {}), base_dir=path.parent),
        tuple(hands),
        autostart,
    )


def output_path(value: str) -> Path:
    if not isinstance(value, str) or not value.strip():
        raise ValidationError("output must be a non-empty path")
    path = Path(value).expanduser().absolute()
    if not path.parent.is_dir():
        raise ValidationError(f"output directory does not exist: {path.parent}")
    return path


def output_revision(path: Path) -> tuple[int, ...] | None:
    """Remember the file present before discovery, never a symlink target."""
    try:
        info = path.lstat()
    except FileNotFoundError:
        return None
    if not stat.S_ISREG(info.st_mode):
        raise ValidationError(
            f"output must be a regular file, not a symlink or directory: {path}"
        )
    return info.st_dev, info.st_ino, info.st_size, info.st_mtime_ns


@dataclass(frozen=True, slots=True)
class SavedDeployment:
    path: Path
    unchanged: bool = False
    backup: Path | None = None


def _existing_deployment(path: Path) -> Deployment | None:
    try:
        return load_deployment(path)
    except HandError:
        # An unrecognized file is never authorization to replace it.
        return None


def _save_alternative(path: Path, deployment: Deployment) -> SavedDeployment:
    """Reuse an equal generated file, but never replace a sibling."""
    for index in count():
        suffix = f"-{index}" if index else ""
        candidate = path.with_name(f"{path.stem}.generated{suffix}{path.suffix}")
        if candidate.is_symlink():
            continue
        if candidate.is_file():
            if _existing_deployment(candidate) == deployment:
                return SavedDeployment(candidate, unchanged=True)
            continue
        try:
            return save_deployment(candidate, deployment)
        except FileExistsError:
            continue


def _backup_deployment(path: Path) -> Path:
    for index in count():
        suffix = f".{index}" if index else ""
        backup = path.with_name(f"{path.name}.bak{suffix}")
        try:
            os.link(path, backup, follow_symlinks=False)
            return backup
        except FileExistsError:
            continue


def save_deployment(
    path: Path, deployment: Deployment, *, previous: tuple[int, ...] | None = None
) -> SavedDeployment:
    """Create only, unless this launch observed an existing file before scanning."""
    if previous is not None:
        if output_revision(path) != previous:
            raise ValidationError(f"output changed during discovery: {path}")
        existing = _existing_deployment(path)
        if existing is None:
            return _save_alternative(path, deployment)
        if existing == deployment:
            return SavedDeployment(path, unchanged=True)

    document = {
        "schema": SCHEMA,
        "version": 1,
        "autostart": deployment.autostart,
        "discovery": discovery_settings(deployment.discovery),
        "hands": [
            {
                "namespace": hand.namespace,
                "match": hand.match,
                "parameters": hand.parameters,
            }
            for hand in deployment.hands
        ],
    }
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", dir=path.parent, delete=False
        ) as stream:
            temporary = Path(stream.name)
            yaml.safe_dump(document, stream, sort_keys=False, allow_unicode=True)
            stream.flush()
            os.fsync(stream.fileno())
        if previous is None:
            # Keep exclusive publication if another process created the file.
            os.link(temporary, path)
            return SavedDeployment(path)
        if output_revision(path) != previous:
            raise ValidationError(f"output changed during discovery: {path}")
        backup = _backup_deployment(path)
        if output_revision(backup) != previous or output_revision(path) != previous:
            raise ValidationError(f"output changed during backup: {path}")
        os.replace(temporary, path)
        return SavedDeployment(path, backup=backup)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def _optional_minicanfd_failure(
    config: DiscoveryConfig,
    failure: DiscoveryFailure,
    deployment: Deployment | None,
) -> bool:
    return (
        failure.backend == "minicanfd"
        and failure.code == "library"
        and failure.cleanup is None
        and config.backends is None
        and not any(name.startswith("minicanfd:") for name in config.channels or ())
        and config.minicanfd == MiniCANFDDiscoveryConfig()
        and not os.environ.get("LINKERBOT_CANFD_LIB")
        and not (
            deployment is not None
            and any(hand.match["backend"] == "minicanfd" for hand in deployment.hands)
        )
    )


def _cleanup_report(
    report: DiscoveryReport,
    config: DiscoveryConfig,
    emit: Callable[[str], None],
    debug: Callable[[str], None] | None,
    deployment: Deployment | None,
) -> None:
    errors = []
    for failure in report.failures:
        location = failure_context(failure)
        if debug is not None:
            debug(location)
        if _optional_minicanfd_failure(config, failure, deployment):
            if not report.verified_candidates:
                emit(
                    "MiniCANFD skipped: optional vendor library unavailable; "
                    "install it only if using MiniCANFD"
                )
            continue
        emit(failure_summary(failure))
        if failure.cleanup is None:
            continue
        for attempt in range(2):
            try:
                failure.cleanup()
                emit(f"discovery probe cleanup completed: {failure_summary(failure)}")
                break
            except Exception as error:  # noqa: BLE001 - retain cleanup diagnostics
                detail = f"{location}; cleanup_cause={exception_details(error)}"
                emit(
                    f"discovery cleanup attempt {attempt + 1} failed: "
                    f"{exception_summary(error)}"
                )
                if debug is not None:
                    debug(detail)
                if attempt == 1:
                    errors.append(detail)
    if errors:
        raise ValidationError(
            f"discovery cleanup incomplete; startup refused: {errors}"
        )


def select_hands(
    config: DiscoveryConfig,
    *,
    single_namespace: str | None = None,
    single_side: str | None = None,
    deployment: Deployment | None = None,
    parameters: Mapping[str, object] | None = None,
    namespace_prefix: str = "",
    scan: Callable[[DiscoveryConfig], DiscoveryReport] | None = None,
    emit: Callable[[str], None] = print,
    debug: Callable[[str], None] | None = None,
) -> tuple[SelectedHand, ...]:
    emit(
        "scanning hand identities: "
        f"channels={', '.join(config.channels) if config.channels else 'available'}; "
        f"backends={', '.join(config.backends) if config.backends else 'platform defaults'}"
    )
    if debug is not None:
        debug("SDK scan budget is a soft deadline")
    try:
        report = (scan or discover_hands)(config)
    except Exception as error:
        if debug is not None:
            debug(f"discovery scan failed: {exception_details(error)}")
        emit(f"discovery scan failed: {exception_summary(error)}")
        raise
    # Clear retained probe connections before selecting, saving or activating.
    _cleanup_report(report, config, emit, debug, deployment)
    for candidate in report.candidates:
        problems = ", ".join(f"{p.code}: {p.message}" for p in candidate.problems)
        emit(candidate_summary(candidate))
        if debug is not None:
            debug(f"{candidate_context(candidate)} {problems}".rstrip())
    if single_namespace is not None:
        if len(report.candidates) > 1:
            emit("single-hand mode requires one target; limit the interfaces:")
            for channel in sorted({c.channel.name for c in report.candidates}):
                emit(
                    "ros2 launch linkerbot_hand_ros hand.launch.py discover:=true "
                    + shlex.quote("channels:=" + channel)
                )
            emit(
                "all verified hands: ros2 launch linkerbot_hand_ros multi_hand.launch.py discover:=true"
            )
        if not report.candidates:
            raise NoHandFoundError(no_candidates_summary(report))
        candidate = report.require_one(allow_partial=single_side is not None)
        # SDK validates identity consistency and physical-side naming too.
        report.named_candidates()
        caps = candidate_profile(candidate, side=single_side)
        selected = (
            SelectedHand(
                HandBinding(
                    normalize_namespace(single_namespace, allow_root=True),
                    candidate_match(candidate, side=single_side),
                    runtime_parameters(
                        candidate.model,
                        caps.side.value,
                        parameters or {},
                        capabilities=caps,
                    ),
                ),
                candidate,
            ),
        )
    elif deployment is not None:
        candidates = list(report.named_candidates().values())
        candidates.extend(c for c in report.partial_candidates if _missing_hop_side(c))
        selected_list = []
        for binding in deployment.hands:
            matches = [
                candidate
                for candidate in candidates
                if binding.match.items()
                <= candidate_match(candidate, side=binding.match["side"]).items()
            ]
            if len(matches) != 1:
                raise ValidationError(
                    f"binding {binding.namespace} matched {len(matches)} hands; "
                    f"expected exactly one for match={binding.match!r}"
                )
            selected_list.append(SelectedHand(binding, matches[0]))
        selected = tuple(selected_list)
    else:
        named = report.named_candidates()
        if not named:
            detail = (
                no_candidates_summary(report)
                if not report.candidates
                else "responding hands have incomplete identity; resolve the reported identity problems"
            )
            raise ValidationError(
                f"no verified hands available for multi-hand startup: {detail}"
            )
        selected = tuple(
            SelectedHand(
                HandBinding(
                    normalize_namespace(namespace_prefix.rstrip("/") + "/" + name),
                    candidate_match(candidate),
                    runtime_parameters(
                        candidate.model,
                        candidate.side.value,
                        parameters or {},
                        capabilities=candidate_profile(candidate),
                    ),
                ),
                candidate,
            )
            for name, candidate in named.items()
        )
    channels = set()
    recipes = set()
    for hand in selected:
        candidate = hand.candidate
        channel = (candidate.channel.provider, candidate.channel.name)
        observed = sum(
            (c.channel.provider, c.channel.name) == channel for c in report.candidates
        )
        if observed > 1 and candidate.wire_protocol is not TransportKind.RS485:
            raise ValidationError(
                "one physical channel cannot control multiple hands; "
                f"namespace={hand.binding.namespace} {candidate_context(candidate)} "
                f"observed_endpoints={observed}"
            )
        if candidate.wire_protocol is TransportKind.RS485:
            channel = (*channel, candidate.address.request_id)
        connection_key = candidate.transport.connection_key
        if (
            candidate.wire_protocol is TransportKind.RS485
            and connection_key is not None
        ):
            connection_key = (connection_key, candidate.address.request_id)
        if channel in channels or (
            connection_key is not None and connection_key in recipes
        ):
            raise ValidationError(
                "one physical channel cannot control multiple hands; "
                f"namespace={hand.binding.namespace} {candidate_context(candidate)}"
            )
        channels.add(channel)
        if connection_key is not None:
            recipes.add(connection_key)
        emit(
            f"binding namespace={hand.binding.namespace} -> {candidate.channel.name} ({candidate.model})"
        )
    return selected


def deployment_from_selection(
    config: DiscoveryConfig, selected: tuple[SelectedHand, ...], autostart: bool
) -> Deployment:
    # Subsequent loads scan only the saved resources, not new ambient devices.
    narrowed = replace(
        config,
        channels=tuple(sorted({h.candidate.channel.name for h in selected})),
        backends=tuple(sorted({h.candidate.channel.provider for h in selected})),
    )
    return Deployment(narrowed, tuple(h.binding for h in selected), autostart)


def _discovery_protocol(wire: str, scheme: str) -> str:
    if wire == "rs485":
        return "modbus_rtu"
    if scheme in {"hop_endpoint", "o30_hop_endpoint"}:
        return "hop"
    if scheme == "l30_z_node_id":
        return "l30_z"
    return "legacy"


def candidate_profile(
    candidate: DiscoveryCandidate, *, side: str | None = None
) -> DeviceCapabilities:
    """Resolve a missing side without replacing the SDK's pinned candidate."""
    if candidate.status is DiscoveryStatus.PARTIAL:
        if not _missing_hop_side(candidate) or side not in ("left", "right"):
            raise IncompleteIdentityError(
                "only HOP with missing_side can use an explicit left or right side"
            )
    elif side is not None and (
        candidate.address.scheme not in {"hop_endpoint", "o30_hop_endpoint"}
        or candidate.side.value != side
        or (
            candidate.reported_side is not None
            and candidate.reported_side.value != side
        )
    ):
        raise ValidationError("explicit discovery side requires matching HOP identity")
    return get_declared_capabilities(
        candidate.model,
        side=None
        if candidate.side is HandSide.NOT_APPLICABLE
        else candidate.side or side,
        protocol=_discovery_protocol(
            candidate.wire_protocol.value, candidate.address.scheme
        ),
        transport_kind=candidate.wire_protocol,
    )
