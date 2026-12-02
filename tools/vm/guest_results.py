"""Acceptance checks for the bounded EDU adapter experiment, not GPU parity."""


import json
import re

# Assertions of tests/vm/rmapi_user_test.c.
RMAPI_USER_CHECKS = 458


def _exact_int(record, field, expected):
    value = record.get(field)
    return type(value) is int and value == expected


def validate_guest_results(results, serial, iommu, *, rmapi_user_checks=RMAPI_USER_CHECKS):
    errors = []
    if not isinstance(results, (list, tuple)) or len(results) != 2:
        return ["expected one MSI and one INTx result"]
    if not all(isinstance(result, dict) for result in results):
        return ["expected both guest results to be JSON objects"]
    if not all(_exact_int(result, "irq_mode", mode) for result, mode in zip(results, (2, 4))):
        errors.append("expected ordered MSI and INTx results")
    for index, result in enumerate(results):
        # Fixed probe, transfer, cold-policy and GPU/event lifetime assertions.
        # Variable DMA polling reads are counted separately.
        if not _exact_int(result, "checks", 144):
            errors.append(f"result {index}: expected 144 distinct assertions")
        for field, minimum in (("rust_backing_checks", 35),
                               ("gpu_cleanup_retries", 1), ("gpu_register_checks", 11),
                               ("gpu_operation_checks", 22),
                               ("dma_poll_reads", 2)):
            value = result.get(field)
            if type(value) is not int or value < minimum:
                errors.append(f"result {index}: missing/incomplete {field}")
        for field, minimum in (("host_os_checks", 9), ("host_irq_checks", 8)):
            value=result.get(field)
            if type(value) is not int or value<minimum:
                errors.append(f"result {index}: missing/incomplete {field}")
        if type(result.get("fault_word_checks")) is not int or result["fault_word_checks"] != 45:
            errors.append(f"result {index}: missing/incomplete fault_word_checks")
        if type(result.get("device_software_checks")) is not int or result["device_software_checks"] != 16:
            errors.append(f"result {index}: missing/incomplete device_software_checks")
        if type(result.get("os_event_checks")) is not int or result["os_event_checks"] != 32:
            errors.append(f"result {index}: missing/incomplete os_event_checks")
        if type(result.get("nano_timer_checks")) is not int or result["nano_timer_checks"] != 29:
            errors.append(f"result {index}: missing/incomplete nano_timer_checks")
        if type(result.get("rom_cpu_checks")) is not int or result["rom_cpu_checks"] != 5:
            errors.append(f"result {index}: missing/incomplete rom_cpu_checks")
        if type(result.get("gpu_registry_checks")) is not int or result["gpu_registry_checks"] != 16:
            errors.append(f"result {index}: missing/incomplete gpu_registry_checks")
        if type(result.get("gpu_registry_cleanup_retries")) is not int or result["gpu_registry_cleanup_retries"] != 1:
            errors.append(f"result {index}: missing/incomplete gpu_registry_cleanup_retries")
        if type(result.get("native_memory_checks")) is not int or result["native_memory_checks"] != 24:
            errors.append(f"result {index}: missing/incomplete native_memory_checks")
        if not _exact_int(result, "thread_state_checks", 12):
            errors.append(f"result {index}: missing/incomplete thread_state_checks")
        for field,expected in (("rom_fw_uc_pages",133),("rom_fw_cached_pages",2),
                                ("rom_fw_wb_pages",135),("rom_fw_wb_retries",1),
                                ("rom_fw_dma_bytes",12305),("rom_fw_removed",1)):
            if not _exact_int(result, field, expected):
                errors.append(f"result {index}: missing/incomplete {field}")
        if type(result.get("rom_fw_checks")) is not int or result["rom_fw_checks"]!=947:
            errors.append(f"result {index}: missing/incomplete rom_fw_checks")
        if result.get("iommu_dma_domain") is not iommu:
            errors.append(f"result {index}: unexpected DMA domain")
        if result.get("gpu_parity") is not False:
            errors.append(f"result {index}: invalid GPU parity claim")
        if not _exact_int(result, "dma_roundtrip_bytes", 64):
            errors.append(f"result {index}: missing DMA round trip")
    # RM API control node driven from guest userspace, once per module load.
    rmapi = re.findall(r"NV_RS_VM_RMAPI_PASS (\{[^\n]*\})", serial)
    if len(rmapi) != 2:
        errors.append("expected two RM API userspace results")
    for text in rmapi:
        try:
            record = json.loads(text)
        except ValueError:
            errors.append("unreadable RM API userspace result")
            continue
        expected = {"checks": rmapi_user_checks, "gpus": 1, "gpu_id": 1}
        if record != expected or any(type(value) is not int for value in record.values()):
            errors.append("missing/incomplete RM API userspace checks")
    if "NV_RS_VM_RMAPI_FAIL" in serial:
        errors.append("RM API userspace test failed")
    for mode in (2, 4):
        if f"NV_RS_VM_CLEAN_UNLOAD_{mode}" not in serial:
            errors.append(f"missing clean unload for IRQ mode {mode}")
    if "NV_RS_VM_FAIL" in serial or "Kernel panic" in serial:
        errors.append("guest reported a failure")
    # "rmapi memory:" is the node's report of system memory records left at its exit.
    for bad in ("refcount_t: underflow", "BUG: scheduling while atomic", "use-after-free",
                "rmapi memory:", "Bad page state", "BUG: Bad page"):
        if bad in serial:
            errors.append("guest reported a lifetime/context violation: " + bad)
    return errors
