"""Secure dynamic parser for IO-Link IODD 1.1 XML device descriptions."""

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple
import xml.etree.ElementTree as ET

from defusedxml import ElementTree as SafeET


XSI_TYPE_ATTR = '{http://www.w3.org/2001/XMLSchema-instance}type'


class IODDValidationError(ValueError):
    """Raised when an IODD XML file is malformed or structurally invalid."""


@dataclass(frozen=True)
class IODDDataType:
    """Data type specification parsed from IODD Datatype or SimpleDatatype."""

    type_name: str
    bit_length: Optional[int] = None
    lower_value: Optional[float] = None
    upper_value: Optional[float] = None
    single_values: Dict[str, str] = field(default_factory=dict)

    def validate_value(self, value: Any) -> Any:
        """Validate and coerce a value against this IODD data type and range."""
        if self.type_name == 'BooleanT':
            if isinstance(value, bool):
                return value
            if isinstance(value, int) and value in (0, 1):
                return bool(value)
            raise IODDValidationError(f'Expected boolean value for BooleanT, got {value!r}')

        if self.type_name in ('UIntegerT', 'IntegerT'):
            if isinstance(value, bool) or not isinstance(value, int):
                raise IODDValidationError(
                    f'Expected integer value for {self.type_name}, got {value!r}'
                )
            if self.type_name == 'UIntegerT' and value < 0:
                raise IODDValidationError(
                    f'Unsigned integer cannot be negative: {value}'
                )
            if self.bit_length is not None and self.bit_length > 0:
                if self.type_name == 'UIntegerT':
                    max_bits = (1 << self.bit_length) - 1
                    min_bits = 0
                else:
                    max_bits = (1 << (self.bit_length - 1)) - 1
                    min_bits = -(1 << (self.bit_length - 1))
                if not (min_bits <= value <= max_bits):
                    raise IODDValidationError(
                        f'Value {value} out of {self.bit_length}-bit {self.type_name} '
                        f'range [{min_bits}, {max_bits}]'
                    )
            if self.lower_value is not None and value < self.lower_value:
                raise IODDValidationError(
                    f'Value {value} below lowerValue {self.lower_value}'
                )
            if self.upper_value is not None and value > self.upper_value:
                raise IODDValidationError(
                    f'Value {value} above upperValue {self.upper_value}'
                )
            return value

        if self.type_name == 'Float32T':
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise IODDValidationError(f'Expected numeric value for Float32T, got {value!r}')
            fval = float(value)
            if self.lower_value is not None and fval < self.lower_value:
                raise IODDValidationError(f'Value {fval} below lowerValue {self.lower_value}')
            if self.upper_value is not None and fval > self.upper_value:
                raise IODDValidationError(f'Value {fval} above upperValue {self.upper_value}')
            return fval

        if self.type_name == 'StringT':
            if not isinstance(value, str):
                raise IODDValidationError(f'Expected string value for StringT, got {value!r}')
            return value

        return value


@dataclass(frozen=True)
class IODDParameter:
    """Device parameter (variable/record item) parsed from VariableCollection."""

    var_id: str
    name: str
    index: int
    subindex: int
    access_rights: str
    data_type: IODDDataType
    default_value: Any = None


@dataclass(frozen=True)
class ProcessDataField:
    """ProcessDataIn or ProcessDataOut field parsed from ProcessDataCollection."""

    name: str
    subindex: int
    bit_offset: int
    bit_length: int
    data_type: IODDDataType


@dataclass(frozen=True)
class IODDDevice:
    """Complete parsed IODD 1.1 device model."""

    vendor_id: str
    device_id: str
    vendor_name: str
    device_name: str
    parameters: Dict[Tuple[int, int], IODDParameter]
    process_data_in_bits: int
    process_data_in_fields: List[ProcessDataField]
    process_data_out_bits: int
    process_data_out_fields: List[ProcessDataField]

    def get_parameter(self, index: int, subindex: int = 0) -> Optional[IODDParameter]:
        """Look up a parameter by (index, subindex)."""
        return self.parameters.get((index, subindex))

    def pack_process_data_out(self, field_values: Dict[str, Any]) -> bytes:
        """Pack ProcessDataOut field values dynamically using XML bit offsets."""
        if self.process_data_out_bits <= 0:
            raise IODDValidationError('IODD defines no ProcessDataOut bit layout')
        byte_len = (self.process_data_out_bits + 7) // 8
        word = 0
        for field_def in self.process_data_out_fields:
            if field_def.name not in field_values:
                continue
            val = field_def.data_type.validate_value(field_values[field_def.name])
            int_val = int(val)
            mask = (1 << field_def.bit_length) - 1
            word |= (int_val & mask) << field_def.bit_offset
        return word.to_bytes(byte_len, byteorder='little', signed=False)

    def unpack_process_data_in(self, raw_bytes: bytes) -> Dict[str, Any]:
        """Unpack ProcessDataIn bytes dynamically using XML bit offsets."""
        if self.process_data_in_bits <= 0:
            raise IODDValidationError('IODD defines no ProcessDataIn bit layout')
        expected_len = (self.process_data_in_bits + 7) // 8
        if len(raw_bytes) < expected_len:
            raise IODDValidationError(
                f'Expected at least {expected_len} ProcessDataIn bytes, got {len(raw_bytes)}'
            )
        word = int.from_bytes(raw_bytes[:expected_len], byteorder='little', signed=False)
        result: Dict[str, Any] = {}
        for field_def in self.process_data_in_fields:
            mask = (1 << field_def.bit_length) - 1
            raw_val = (word >> field_def.bit_offset) & mask
            if field_def.data_type.type_name == 'BooleanT':
                result[field_def.name] = bool(raw_val)
            elif field_def.data_type.type_name == 'IntegerT' and field_def.bit_length > 0:
                sign_bit = 1 << (field_def.bit_length - 1)
                result[field_def.name] = (raw_val ^ sign_bit) - sign_bit
            else:
                result[field_def.name] = raw_val
        return result


def _local_tag(tag: str) -> str:
    if '}' in tag:
        return tag.split('}', 1)[1]
    return tag


def _find_child(elem: ET.Element, name: str) -> Optional[ET.Element]:
    for child in elem:
        if _local_tag(child.tag) == name:
            return child
    return None


def _findall_descendants(elem: ET.Element, name: str) -> List[ET.Element]:
    return [node for node in elem.iter() if _local_tag(node.tag) == name]


def _parse_int(raw: Optional[str], field_name: str) -> int:
    if raw is None:
        raise IODDValidationError(f'Missing required integer attribute {field_name}')
    try:
        return int(raw, 0)
    except ValueError as exc:
        raise IODDValidationError(
            f'Invalid integer value {raw!r} for {field_name}'
        ) from exc


def _parse_optional_number(raw: Optional[str]) -> Optional[float]:
    if raw is None:
        return None
    try:
        return float(raw)
    except ValueError as exc:
        raise IODDValidationError(f'Invalid numeric range bound {raw!r}') from exc


def _coerce_default(raw: Optional[str], dtype: IODDDataType) -> Any:
    if raw is None:
        return None
    if dtype.type_name == 'BooleanT':
        lowered = raw.strip().lower()
        if lowered in ('true', '1'):
            return True
        if lowered in ('false', '0'):
            return False
        raise IODDValidationError(f'Invalid BooleanT defaultValue {raw!r}')
    if dtype.type_name in ('UIntegerT', 'IntegerT'):
        return dtype.validate_value(_parse_int(raw, 'defaultValue'))
    if dtype.type_name == 'Float32T':
        val = _parse_optional_number(raw)
        return dtype.validate_value(val)
    return raw


def _extract_texts(root: ET.Element) -> Dict[str, str]:
    texts: Dict[str, str] = {}
    ext = _find_child(root, 'ExternalTextCollection')
    if ext is None:
        return texts
    primary = _find_child(ext, 'PrimaryLanguage')
    scope = primary if primary is not None else ext
    for text_elem in _findall_descendants(scope, 'Text'):
        tid = text_elem.attrib.get('id')
        val = text_elem.attrib.get('value')
        if tid and val is not None:
            texts[tid] = val
    return texts


def _resolve_name(
    elem: ET.Element,
    texts: Dict[str, str],
    fallback: str,
    tag_names: Tuple[str, ...] = ('Name',),
) -> str:
    for tag_name in tag_names:
        name_elem = _find_child(elem, tag_name)
        if name_elem is not None:
            tid = name_elem.attrib.get('textId')
            if tid and tid in texts:
                return texts[tid]
            if tid:
                return tid
    return fallback


def _get_xsi_type(elem: ET.Element) -> str:
    raw = elem.attrib.get(XSI_TYPE_ATTR) or elem.attrib.get('type') or ''
    if ':' in raw:
        return raw.split(':', 1)[1]
    return raw


def _parse_simple_datatype(elem: ET.Element, texts: Dict[str, str]) -> IODDDataType:
    type_name = _get_xsi_type(elem)
    if not type_name:
        raise IODDValidationError(f'Datatype element <{_local_tag(elem.tag)}> missing xsi:type')

    bit_length: Optional[int] = None
    if 'bitLength' in elem.attrib:
        bit_length = _parse_int(elem.attrib['bitLength'], 'bitLength')
    elif type_name == 'BooleanT':
        bit_length = 1

    lower_val: Optional[float] = None
    upper_val: Optional[float] = None
    vr = _find_child(elem, 'ValueRange')
    if vr is not None:
        lower_val = _parse_optional_number(vr.attrib.get('lowerValue'))
        upper_val = _parse_optional_number(vr.attrib.get('upperValue'))

    single_values: Dict[str, str] = {}
    for sv in _findall_descendants(elem, 'SingleValue'):
        val = sv.attrib.get('value')
        if val is not None:
            single_values[val] = _resolve_name(sv, texts, val)

    return IODDDataType(
        type_name=type_name,
        bit_length=bit_length,
        lower_value=lower_val,
        upper_value=upper_val,
        single_values=single_values,
    )


def _extract_datatype_catalog(
    dev_func: ET.Element, texts: Dict[str, str]
) -> Dict[str, ET.Element]:
    catalog: Dict[str, ET.Element] = {}
    collection = _find_child(dev_func, 'DatatypeCollection')
    if collection is None:
        return catalog
    for dt_elem in collection:
        if _local_tag(dt_elem.tag) == 'Datatype' and 'id' in dt_elem.attrib:
            catalog[dt_elem.attrib['id']] = dt_elem
    return catalog


def _resolve_datatype_elem(
    parent: ET.Element, catalog: Dict[str, ET.Element]
) -> Optional[ET.Element]:
    for tag_name in ('Datatype', 'SimpleDatatype'):
        inline = _find_child(parent, tag_name)
        if inline is not None:
            return inline
    ref = _find_child(parent, 'DatatypeRef')
    if ref is not None:
        dt_id = ref.attrib.get('datatypeId')
        if not dt_id or dt_id not in catalog:
            raise IODDValidationError(f'Unresolved DatatypeRef datatypeId={dt_id!r}')
        return catalog[dt_id]
    return None


def _parse_variables(
    dev_func: ET.Element,
    catalog: Dict[str, ET.Element],
    texts: Dict[str, str],
) -> Dict[Tuple[int, int], IODDParameter]:
    params: Dict[Tuple[int, int], IODDParameter] = {}
    var_coll = _find_child(dev_func, 'VariableCollection')
    if var_coll is None:
        raise IODDValidationError('IODD DeviceFunction missing VariableCollection')

    for var_elem in var_coll:
        if _local_tag(var_elem.tag) != 'Variable':
            continue
        var_id = var_elem.attrib.get('id', '')
        index = _parse_int(var_elem.attrib.get('index'), 'Variable/@index')
        access = var_elem.attrib.get('accessRights', '').strip().lower()
        if access not in ('ro', 'rw', 'wo'):
            raise IODDValidationError(
                f'Variable {var_id or index} has invalid accessRights {access!r}'
            )
        var_name = _resolve_name(var_elem, texts, var_id or f'Index_{index}')
        dt_elem = _resolve_datatype_elem(var_elem, catalog)
        if dt_elem is None:
            raise IODDValidationError(f'Variable {var_name} (index {index}) missing Datatype')

        xsi_type = _get_xsi_type(dt_elem)
        if xsi_type == 'RecordT':
            record_items = [c for c in dt_elem if _local_tag(c.tag) == 'RecordItem']
            if not record_items:
                raise IODDValidationError(
                    f'RecordT variable {var_name} (index {index}) has no RecordItem entries'
                )
            for item in record_items:
                subindex = _parse_int(item.attrib.get('subindex'), 'RecordItem/@subindex')
                item_name = _resolve_name(item, texts, f'{var_name}_sub{subindex}')
                item_dt_elem = _resolve_datatype_elem(item, catalog)
                if item_dt_elem is None:
                    raise IODDValidationError(
                        f'RecordItem {item_name} ({index}.{subindex}) missing SimpleDatatype'
                    )
                item_dtype = _parse_simple_datatype(item_dt_elem, texts)
                default_val = _coerce_default(item.attrib.get('defaultValue'), item_dtype)
                params[(index, subindex)] = IODDParameter(
                    var_id=var_id,
                    name=item_name,
                    index=index,
                    subindex=subindex,
                    access_rights=access,
                    data_type=item_dtype,
                    default_value=default_val,
                )
        else:
            dtype = _parse_simple_datatype(dt_elem, texts)
            default_val = _coerce_default(var_elem.attrib.get('defaultValue'), dtype)
            params[(index, 0)] = IODDParameter(
                var_id=var_id,
                name=var_name,
                index=index,
                subindex=0,
                access_rights=access,
                data_type=dtype,
                default_value=default_val,
            )

    return params


def _parse_process_data_direction(
    pd_elem: Optional[ET.Element],
    catalog: Dict[str, ET.Element],
    texts: Dict[str, str],
) -> Tuple[int, List[ProcessDataField]]:
    if pd_elem is None:
        return 0, []
    total_bits = _parse_int(pd_elem.attrib.get('bitLength'), 'ProcessData/@bitLength')
    dt_elem = _resolve_datatype_elem(pd_elem, catalog)
    if dt_elem is None:
        raise IODDValidationError(f'{_local_tag(pd_elem.tag)} missing Datatype')

    fields: List[ProcessDataField] = []
    xsi_type = _get_xsi_type(dt_elem)
    if xsi_type == 'RecordT':
        for item in dt_elem:
            if _local_tag(item.tag) != 'RecordItem':
                continue
            subindex = _parse_int(item.attrib.get('subindex'), 'RecordItem/@subindex')
            bit_offset = _parse_int(item.attrib.get('bitOffset'), 'RecordItem/@bitOffset')
            item_dt_elem = _resolve_datatype_elem(item, catalog)
            if item_dt_elem is None:
                raise IODDValidationError('ProcessData RecordItem missing SimpleDatatype')
            dtype = _parse_simple_datatype(item_dt_elem, texts)
            bit_length = dtype.bit_length if dtype.bit_length is not None else 1
            if bit_offset < 0 or bit_offset + bit_length > total_bits:
                raise IODDValidationError(
                    f'ProcessData field bit range [{bit_offset}, {bit_offset + bit_length}) '
                    f'exceeds total bitLength {total_bits}'
                )
            name = _resolve_name(item, texts, f'pd_sub{subindex}')
            fields.append(
                ProcessDataField(
                    name=name,
                    subindex=subindex,
                    bit_offset=bit_offset,
                    bit_length=bit_length,
                    data_type=dtype,
                )
            )
    else:
        dtype = _parse_simple_datatype(dt_elem, texts)
        bit_length = dtype.bit_length if dtype.bit_length is not None else total_bits
        name = _resolve_name(pd_elem, texts, _local_tag(pd_elem.tag))
        fields.append(
            ProcessDataField(
                name=name,
                subindex=0,
                bit_offset=0,
                bit_length=bit_length,
                data_type=dtype,
            )
        )
    return total_bits, fields


def parse_iodd_file(xml_path: str | Path) -> IODDDevice:
    """Securely parse and validate an IODD 1.1 XML file from disk."""
    path = Path(xml_path)
    if not path.is_file():
        raise FileNotFoundError(f'IODD XML file not found: {path}')

    try:
        tree = SafeET.parse(str(path))
    except Exception as exc:
        raise IODDValidationError(f'Failed to parse IODD XML {path}: {exc}') from exc

    root = tree.getroot()
    if root is None or _local_tag(root.tag) != 'IODevice':
        raise IODDValidationError('Invalid IODD XML: root element must be <IODevice>')

    texts = _extract_texts(root)
    profile_body = _find_child(root, 'ProfileBody')
    if profile_body is None:
        raise IODDValidationError('Invalid IODD XML: missing <ProfileBody>')

    dev_ident = _find_child(profile_body, 'DeviceIdentity')
    if dev_ident is None:
        raise IODDValidationError('Invalid IODD XML: missing <DeviceIdentity>')
    vendor_id = dev_ident.attrib.get('vendorId', '')
    device_id = dev_ident.attrib.get('deviceId', '')
    vendor_name = dev_ident.attrib.get('vendorName', '')
    device_name = _resolve_name(
        dev_ident, texts, 'UnknownIODDDevice', tag_names=('DeviceName', 'Name')
    )

    dev_func = _find_child(profile_body, 'DeviceFunction')
    if dev_func is None:
        raise IODDValidationError('Invalid IODD XML: missing <DeviceFunction>')

    catalog = _extract_datatype_catalog(dev_func, texts)
    parameters = _parse_variables(dev_func, catalog, texts)

    pd_in_bits = 0
    pd_in_fields: List[ProcessDataField] = []
    pd_out_bits = 0
    pd_out_fields: List[ProcessDataField] = []

    pd_coll = _find_child(dev_func, 'ProcessDataCollection')
    if pd_coll is not None:
        pd_elem = _find_child(pd_coll, 'ProcessData')
        if pd_elem is not None:
            pd_in_bits, pd_in_fields = _parse_process_data_direction(
                _find_child(pd_elem, 'ProcessDataIn'), catalog, texts
            )
            pd_out_bits, pd_out_fields = _parse_process_data_direction(
                _find_child(pd_elem, 'ProcessDataOut'), catalog, texts
            )

    return IODDDevice(
        vendor_id=vendor_id,
        device_id=device_id,
        vendor_name=vendor_name,
        device_name=device_name,
        parameters=parameters,
        process_data_in_bits=pd_in_bits,
        process_data_in_fields=pd_in_fields,
        process_data_out_bits=pd_out_bits,
        process_data_out_fields=pd_out_fields,
    )
