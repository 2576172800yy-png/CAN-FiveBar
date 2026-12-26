#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""b23-c01 静态断言：CAN 构建的 Qt 界面必须诚实显示停止/急停结果。

不编译、不连服务，只检查源码文本。断言项：
  C1  新文案存在（E_NOT_READY 停止失败 -> 「停止未能送到总线，请人工确认/断 12 V」）
  C2  stop/estop 应答按 type 单独分支，且该分支不再使用「控制服务未就绪」
  C3  其他错误码的既有中文映射仍在（泛化路径未被删除）
  C4  其他错误码文案附服务端 message（细节不吞）
  C5  只有 ok:true 的 stop/estop 应答才提示「已发送」；请求时只提示「等待应答确认」
  C6  停止失败/超时保持保守（m_ready=false + 诚实 reason）
  C7  未改心跳与租期参数（m_poll 100 ms、ack 看门狗 2000 ms 新增、hold 300/1200 未动）
  C8  #ifdef/#endif 配对（4 个改动文件）
  C9  协议字段未改（请求仍是 id/type/payload，stop/estop type 与空 payload 不变）
  C10 未新增消息类型（写侧 type 字面量仍只有 jog/jog_hold/jog_release）
  C11 行为测试与构建入口已就绪（b24-c01 起在 VM 内真跑，本脚本仍只查文本）
  C12 (r2-A) 停止失败锁定窗 + status 就绪判据加 heartbeat_active/!m_stopFailed
  C13 (r2-B) stopRejected 界面处理器不再重复打 UI_STOP_REJECTED
  C14 (r2-C) selectActualMode 仅在模拟→实际时发 stop
  C15 (r2-D) emergencyStop 只有实际模式报“已请求”，模拟模式沿用原文案
  C16 (r2) deactivate/disconnected 清看门狗与陈旧 pending
  C17 (r2→b24) takePendingStop 严格配对的原因已写入注释
  C18 (b24-A) 配对实现：无 id 且同类型恰 1 条才兜底；有 id 不匹配绝不清 pending
  C19 (b24-A) 迟到/不配对应答整条忽略（UI_STOP_ACK_STALE，不碰 accepted/rejected/锁定窗）
  C20 (b24-B) 方向键成员化 + applyAxisButtons 判据 + 三处调用 + endHold 收紧
  C21 (b24-C) QSS 禁用态改灰并补 start/reverse/reset 的 :disabled
  C22 (b24-D) 新测试入口与用例齐全（test_stop_ack 两例 + test_ui_buttons 六例）

默认输出：working/b24-c01/check-stop-message.txt（b24-c01 只落本卡工作目录；
evidence/ 内的历史文件不改不删）。

用法（宿主）：
  python3 tests/check_stop_message.py [输出文件]
"""

import hashlib
import re
import sys
from datetime import datetime
from pathlib import Path

TESTS_DIR = Path(__file__).resolve().parent
QT_DIR = TESTS_DIR.parent
ROOT = QT_DIR.parent

SERVICE_CPP = QT_DIR / "servicejointcontroller.cpp"
SERVICE_H = QT_DIR / "servicejointcontroller.h"
MW_CPP = QT_DIR / "mainwindow.cpp"
MW_H = QT_DIR / "mainwindow.h"
UI_SERVICE = ROOT / "can-linux" / "canlink" / "ui_service.py"

REQUIRED_STOP_TEXT = "停止未能送到总线，请人工确认/断 12 V"
OLD_GENERIC_TEXT = "控制服务未就绪"

results = []


def read(path):
    return path.read_text(encoding="utf-8")


def check(cid, title, ok, detail=""):
    results.append((cid, title, bool(ok), detail))


def block_after(text, start_pattern, depth_marker="continue;", max_lines=60):
    """取 start_pattern 命中行之后（含）的一段块，直到第一次出现 depth_marker 的行。"""
    lines = text.splitlines()
    for index, line in enumerate(lines):
        if re.search(start_pattern, line):
            collected = []
            for offset in range(index, min(index + max_lines, len(lines))):
                collected.append(lines[offset])
                if depth_marker and depth_marker in lines[offset] and offset > index:
                    return "\n".join(collected)
            return "\n".join(collected)
    return ""


def function_body(text, signature):
    """从函数签名行到第一个顶格 '}' 行（简化但稳定的边界）。"""
    lines = text.splitlines()
    for index, line in enumerate(lines):
        if line.startswith(signature):
            body = [line]
            for offset in range(index + 1, len(lines)):
                body.append(lines[offset])
                if lines[offset].startswith("}"):
                    return "\n".join(body)
            return "\n".join(body)
    return ""


def main():
    run_time = datetime.now().astimezone().isoformat(timespec="seconds")
    service_cpp = read(SERVICE_CPP)
    service_h = read(SERVICE_H)
    mw_cpp = read(MW_CPP)
    mw_h = read(MW_H)

    stop_error_body = function_body(service_cpp, "QString ServiceJointController::stopErrorText")
    fail_stop_body = function_body(service_cpp, "void ServiceJointController::failStop")
    ack_expired_body = function_body(service_cpp, "void ServiceJointController::onStopAckExpired")
    request_stop_body = function_body(service_cpp, "void ServiceJointController::requestStop")
    response_stop_block = block_after(
        service_cpp, r'responseType == QStringLiteral\("stop"\)', "continue;", 40)

    # C1 新文案存在，且位于 E_NOT_READY 分支
    not_ready_branch = block_after(stop_error_body, r'code == QStringLiteral\("E_NOT_READY"\)', None, 12)
    check(
        "C1",
        "新文案存在且属于 stop/estop 的 E_NOT_READY 分支",
        REQUIRED_STOP_TEXT in stop_error_body and REQUIRED_STOP_TEXT in not_ready_branch,
        "stopErrorText 内命中=%s，E_NOT_READY 分支内命中=%s"
        % (REQUIRED_STOP_TEXT in stop_error_body, REQUIRED_STOP_TEXT in not_ready_branch),
    )

    # C2 stop/estop 按 type 分支，且不落回泛化文案
    check(
        "C2",
        "stop/estop 应答按 type 单独分支且不再使用「%s」" % OLD_GENERIC_TEXT,
        bool(response_stop_block)
        and OLD_GENERIC_TEXT not in response_stop_block
        and "failStop(" in response_stop_block
        and "stopAccepted(" in response_stop_block
        and "takePendingStop(" in response_stop_block,
        "块长度=%d 行，含 failStop=%s，含 stopAccepted=%s，含旧文案=%s"
        % (
            len(response_stop_block.splitlines()),
            "failStop(" in response_stop_block,
            "stopAccepted(" in response_stop_block,
            OLD_GENERIC_TEXT in response_stop_block,
        ),
    )

    # C3 泛化映射仍在（非 stop/estop 错误行为不变）
    legacy = [
        "E_LEVEL", "E_NO_HEARTBEAT", "E_STALE_FEEDBACK",
        "E_AXIS_FAULT", "E_LIMIT", "E_NOT_READY",
    ]
    legacy_ok = all('QStringLiteral("%s")' % code in service_cpp for code in legacy)
    generic_line = re.search(
        r'\{\s*QStringLiteral\("E_NOT_READY"\)\s*,\s*QStringLiteral\("%s"\)\s*\}' % OLD_GENERIC_TEXT,
        service_cpp,
    )
    check(
        "C3",
        "其他错误码的既有中文映射仍在（泛化路径未被删除）",
        legacy_ok and generic_line is not None,
        "6 个错误码字面量齐全=%s，泛化 E_NOT_READY 映射存在=%s" % (legacy_ok, generic_line is not None),
    )

    # C4 其他错误码文案附服务端 message
    check(
        "C4",
        "其他错误码文案附服务端 message（细节不吞）",
        stop_error_body.count("（服务应答：") >= 2 and "message" in stop_error_body,
        "stopErrorText 内「服务应答：」出现 %d 次" % stop_error_body.count("（服务应答："),
    )

    # C5 只有 ok:true 的应答才提示「已发送」（r2：实际模式才报“已请求”）
    emergency_body = function_body(mw_cpp, "void MainWindow::emergencyStop()")
    inner_can = ""
    non_can = ""
    ifdef_starts = [m.start() for m in re.finditer(r'#ifdef CAN_SERVICE_BACKEND', emergency_body)]
    if ifdef_starts:
        tail = emergency_body[ifdef_starts[-1]:]
        split_match = re.search(r'#else(.*?)#endif', tail, re.S)
        if split_match:
            non_can = split_match.group(1)
            inner_can = tail[:split_match.start()]

    accepted_body = block_after(
        mw_cpp, r'&ServiceJointController::stopAccepted', "});", 12)
    rejected_body = block_after(
        mw_cpp, r'&ServiceJointController::stopRejected', "});", 12)

    requested_idx = emergency_body.find("已请求软件停止")
    sent_idx = emergency_body.find("已发送软件停止请求")
    sent_literal_ok = "已发送软件" in accepted_body
    runtime_guard_ok = "m_controller == m_realController" in inner_can and "已请求软件停止" in inner_can
    sim_branch_ok = "已发送软件停止请求" in inner_can  # 实际模式的 else 分支（模拟模式）沿用旧文案
    order_ok = requested_idx != -1 and (sent_idx == -1 or requested_idx < sent_idx)
    legacy_kept = "已发送软件停止请求；它不能替代实体急停" in non_can
    rejected_ok = "stopRejected" in mw_cpp and "showMessage(reason" in rejected_body

    check(
        "C5",
        "只有 ok:true 的 stop/estop 应答才提示「已发送」；实际模式只报“已请求”",
        sent_literal_ok and runtime_guard_ok and sim_branch_ok and order_ok and legacy_kept and rejected_ok,
        "ack 处理器含「已发送软件」=%s；运行时守卫+m_controller==m_realController=%s；"
        "模拟分支沿用旧文案=%s；「已请求」先于「已发送」=%s；非 CAN 旧提示保留=%s；拒绝路径显示原因=%s"
        % (sent_literal_ok, runtime_guard_ok, sim_branch_ok, order_ok, legacy_kept, rejected_ok),
    )

    # C6 失败/超时保持保守
    conservative_ok = (
        "m_ready = false;" in fail_stop_body
        and "emit readinessChanged(false, reason);" in fail_stop_body
        and "emit stopRejected(kind, reason);" in fail_stop_body
        and "m_ready = false;" in ack_expired_body
        and "未确认" in ack_expired_body
        and "stopRejected" in ack_expired_body
    )
    check(
        "C6",
        "停止失败/应答超时保持保守（m_ready=false + 诚实 reason）",
        conservative_ok,
        "failStop 保守=%s，超时分支保守=%s"
        % (
            "m_ready = false;" in fail_stop_body and "readinessChanged(false, reason)" in fail_stop_body,
            "m_ready = false;" in ack_expired_body and "未确认" in ack_expired_body,
        ),
    )

    # C7 心跳与租期参数未改
    params_ok = (
        "m_poll.setInterval(100)" in service_cpp
        and "m_stopAckTimer.setInterval(2000)" in service_cpp
        and "m_stopFailureTimer.setInterval(2500)" in service_cpp
        and "m_holdTimer->setInterval(300)" in mw_cpp
        and "m_holdWatchdog->setInterval(1200)" in mw_cpp
    )
    check(
        "C7",
        "心跳/租期参数未改，ack 看门狗与失败锁定窗都是新增的独立定时器",
        params_ok,
        "m_poll=100ms 保留=%s，ack=2000ms=%s，锁定窗=2500ms=%s，hold=300/1200 未动=%s"
        % (
            "m_poll.setInterval(100)" in service_cpp,
            "m_stopAckTimer.setInterval(2000)" in service_cpp,
            "m_stopFailureTimer.setInterval(2500)" in service_cpp,
            "m_holdTimer->setInterval(300)" in mw_cpp and "m_holdWatchdog->setInterval(1200)" in mw_cpp,
        ),
    )

    # C8 #ifdef 配对
    pair_ok = True
    pair_detail = []
    for path in (SERVICE_CPP, SERVICE_H, MW_CPP, MW_H):
        text = read(path)
        opens = len(re.findall(r"^\s*#\s*(?:if|ifdef|ifndef)\b", text, re.M))
        closes = len(re.findall(r"^\s*#\s*endif\b", text, re.M))
        pair_ok = pair_ok and opens == closes
        pair_detail.append("%s %d/%d" % (path.name, opens, closes))
    check("C8", "#ifdef/#endif 配对", pair_ok, "；".join(pair_detail))

    # C9 协议字段未改
    wire_ok = (
        bool(request_stop_body)
        and 'QStringLiteral("payload"), QJsonObject{}' in request_stop_body
        and 'QStringLiteral("type"), kind' in request_stop_body
        and 'QStringLiteral("id"), id' in request_stop_body
        and 'requestStop(QStringLiteral("stop"))' in service_cpp
        and 'requestStop(QStringLiteral("estop"))' in service_cpp
    )
    write_keys = set(re.findall(r'\{\s*QStringLiteral\("([a-z_]+)"\)\s*,', service_cpp))
    allowed_write = {"id", "type", "payload", "axis", "direction", "level"}
    read_keys = set(re.findall(r'value\(\s*QStringLiteral\("([a-z_]+)"\)', service_cpp))
    allowed_read = {
        "ok", "type", "id", "payload", "error", "code", "message",
        "axes", "feedback_fresh", "heartbeat_active", "counts", "angle_deg",
        "mode", "duty", "fault", "A", "B",
    }
    protocol_ok = wire_ok and write_keys <= allowed_write and read_keys <= allowed_read
    ui_service_hash = hashlib.sha256(UI_SERVICE.read_bytes()).hexdigest()
    ui_service_ok = (
        "E_NOT_READY', '停止未能送到总线'" in read(UI_SERVICE)
        and "kind in ('stop', 'estop')" in read(UI_SERVICE)
    )
    check(
        "C9",
        "协议字段未改（请求仍 id/type/payload；stop/estop 保留；服务端停止语义未动）",
        protocol_ok and ui_service_ok,
        "write_keys=%s；write 越界=%s；read 越界=%s；ui_service.py 停止语义命中=%s；ui_service.py sha256=%s"
        % (
            sorted(write_keys),
            sorted(write_keys - allowed_write),
            sorted(read_keys - allowed_read),
            ui_service_ok,
            ui_service_hash,
        ),
    )

    # C10 未新增消息类型
    inline_types = set(re.findall(
        r'\{\s*QStringLiteral\("type"\)\s*,\s*QStringLiteral\("([a-z_]+)"\)', service_cpp))
    check(
        "C10",
        "未新增消息类型（写侧内联 type 仍只有 jog/jog_hold/jog_release）",
        inline_types == {"jog", "jog_hold", "jog_release"},
        "内联 type=%s" % sorted(inline_types),
    )

    # C11 行为测试已备好，供 b23-c02 在 VM 内编译运行（本脚本不运行它）
    stop_ack_test = TESTS_DIR / "can-service" / "test_stop_ack.cpp"
    stop_ack_pro = TESTS_DIR / "can-service" / "qt-stop-ack.pro"
    test_text = read(stop_ack_test) if stop_ack_test.exists() else ""
    pro_text = read(stop_ack_pro) if stop_ack_pro.exists() else ""
    behavior_ok = (
        stop_ack_test.exists()
        and stop_ack_pro.exists()
        and "unconfirmedStopShowsBusMessage" in test_text
        and "acknowledgedStopEmitsAccepted" in test_text
        and "missingReplyReportsUnconfirmed" in test_text
        and "estopIsHandledByType" in test_text
        and REQUIRED_STOP_TEXT in test_text
        and "servicejointcontroller.cpp" in pro_text
        and "CAN_SERVICE_BACKEND" in pro_text
    )
    check(
        "C11",
        "行为测试与构建入口已就绪（b24-c01 起在 VM 内真跑）",
        behavior_ok,
        "test_stop_ack.cpp 存在=%s，qt-stop-ack.pro 存在=%s，四个用例齐全=%s"
        % (
            stop_ack_test.exists(),
            stop_ack_pro.exists(),
            all(name in test_text for name in
                ("unconfirmedStopShowsBusMessage", "acknowledgedStopEmitsAccepted",
                 "missingReplyReportsUnconfirmed", "estopIsHandledByType")),
        ),
    )

    # C12 (r2-A) 停止失败锁定窗：就绪位不得被 100 ms 后的 status 立刻翻回 true
    status_ready_line = ""
    for line in service_cpp.splitlines():
        if "m_ready = valid" in line:
            status_ready_line = line
            break
    lock_ok = (
        "bool m_stopFailed = false;" in service_h
        and "QTimer m_stopFailureTimer;" in service_h
        and "m_stopFailureTimer.setSingleShot(true)" in service_cpp
        and "m_stopFailureTimer.setInterval(2500)" in service_cpp
        and "m_stopFailed = true;" in fail_stop_body
        and "m_stopFailureTimer.start();" in fail_stop_body
        and "m_stopFailed = false;" in service_cpp
        and "m_stopFailureTimer.stop();" in service_cpp
        and "heartbeatActive" in status_ready_line
        and "!m_stopFailed" in status_ready_line
        and 'payload.value(QStringLiteral("heartbeat_active")).toBool(true)' in service_cpp
        and "停止未确认，运动已锁定" in service_cpp
    )
    check(
        "C12",
        "(r2-A) 停止失败/超时进入 2.5 s 锁定窗，status 就绪判据加 heartbeat_active 与 !m_stopFailed",
        lock_ok,
        "头文件字段=%s；定时器 2500=%s；failStop 置位+启动=%s；ack 清除+停止=%s；"
        "status 判据行=%s；缺省 heartbeat_active=true=%s；锁定 reason=%s"
        % (
            "bool m_stopFailed = false;" in service_h and "QTimer m_stopFailureTimer;" in service_h,
            "m_stopFailureTimer.setInterval(2500)" in service_cpp,
            "m_stopFailed = true;" in fail_stop_body and "m_stopFailureTimer.start();" in fail_stop_body,
            "m_stopFailed = false;" in service_cpp and "m_stopFailureTimer.stop();" in service_cpp,
            status_ready_line.strip(),
            'payload.value(QStringLiteral("heartbeat_active")).toBool(true)' in service_cpp,
            "停止未确认，运动已锁定" in service_cpp,
        ),
    )

    # C13 (r2-B) 一次失败只留一条 UI_STOP_REJECTED 日志
    rejected_ui_log = mw_cpp.count('qWarning().noquote() << "UI_STOP_REJECTED')
    check(
        "C13",
        "(r2-B) stopRejected 界面处理器不再重复打印 UI_STOP_REJECTED",
        rejected_ui_log == 0
        and service_cpp.count('qWarning().noquote() << "UI_STOP_REJECTED') == 1,
        "mainwindow.cpp 打印点=%d（应为 0），servicejointcontroller.cpp 打印点=%d（应为 1）"
        % (rejected_ui_log, service_cpp.count('qWarning().noquote() << "UI_STOP_REJECTED')),
    )

    # C14 (r2-C) 已在实际模式时不重复发 stop
    actual_mode_body = function_body(mw_cpp, "void MainWindow::selectActualMode()")
    check(
        "C14",
        "(r2-C) selectActualMode 仅在从模拟切到实际时发 stop",
        "m_controller != m_realController" in actual_mode_body
        and "if (m_controller)\n        m_controller->stop();" not in actual_mode_body,
        "守卫存在=%s；无条件 stop 已移除=%s"
        % (
            "m_controller != m_realController" in actual_mode_body,
            "if (m_controller)\n        m_controller->stop();" not in actual_mode_body,
        ),
    )

    # C15 (r2-D) emergencyStop 提示按运行时模式判断（见 C5 的 inner_can/non_can 解析）
    check(
        "C15",
        "(r2-D) emergencyStop 只有实际模式报“已请求”，模拟模式沿用原文案",
        "if (m_controller == m_realController) {" in inner_can
        and "已请求软件停止" in inner_can
        and "已发送软件停止请求" in inner_can
        and "已发送软件停止请求；它不能替代实体急停" in non_can,
        "运行时守卫=%s；CAN 侧两文案=%s/%s；非 CAN 原文案=%s"
        % (
            "if (m_controller == m_realController) {" in inner_can,
            "已请求软件停止" in inner_can,
            "已发送软件停止请求" in inner_can,
            "已发送软件停止请求；它不能替代实体急停" in non_can,
        ),
    )

    # C16 (r2-卡内1) deactivate/disconnected 清停止看门狗与陈旧 pending
    deactivate_body = function_body(service_cpp, "void ServiceJointController::deactivate()")
    disconnected_block = block_after(
        service_cpp, r'&QTcpSocket::disconnected', None, 8)
    check(
        "C16",
        "(r2) deactivate 与 disconnected 分支都停看门狗并清 pending",
        "m_stopAckTimer.stop(); m_pendingStops.clear();" in deactivate_body
        and "m_stopAckTimer.stop(); m_pendingStops.clear();" in disconnected_block,
        "deactivate 清理=%s；disconnected 清理=%s"
        % (
            "m_stopAckTimer.stop(); m_pendingStops.clear();" in deactivate_body,
            "m_stopAckTimer.stop(); m_pendingStops.clear();" in disconnected_block,
        ),
    )

    # C17 (r2→b24) takePendingStop 严格配对的原因已写进注释
    take_pending_body = function_body(service_cpp, "bool ServiceJointController::takePendingStop")
    check(
        "C17",
        "(r2→b24) takePendingStop 严格配对的原因已写入注释",
        "迟到应答不得覆盖" in service_cpp and "绝不清任何 pending" in service_cpp,
        "「迟到应答不得覆盖」=%s；「绝不清任何 pending」=%s"
        % ("迟到应答不得覆盖" in service_cpp, "绝不清任何 pending" in service_cpp),
    )

    # C18 (b24-A) 配对实现：无 id 才兜底，且同类型恰好一条；有 id 不匹配不清 pending
    pairing_ok = (
        "if (id != 0 && m_pendingStops.contains(id))" in take_pending_body
        and "if (!found && id == 0)" in take_pending_body
        and "if (sameKind == 1)" in take_pending_body
        and "m_pendingStops.remove(onlyId)" in take_pending_body
        and take_pending_body.count("erase(") == 0
    )
    check(
        "C18",
        "(b24-A) 只有 id 命中才算配对；无 id 且同类型恰 1 条才兜底，有 id 不匹配不清 pending",
        pairing_ok,
        "id 命中分支=%s；无 id 兜底分支=%s；sameKind==1=%s；无 erase 式按类型清理=%s"
        % (
            "if (id != 0 && m_pendingStops.contains(id))" in take_pending_body,
            "if (!found && id == 0)" in take_pending_body,
            "if (sameKind == 1)" in take_pending_body,
            take_pending_body.count("erase(") == 0,
        ),
    )

    # C19 (b24-A) 迟到应答整条忽略：只打 UI_STOP_ACK_STALE，不产生确认/拒绝/解锁
    stale_branch = ""
    if "if (!takePendingStop(" in response_stop_block:
        head = response_stop_block.index("if (!takePendingStop(")
        cut = response_stop_block.find("} else if", head)
        stale_branch = response_stop_block[head:cut if cut != -1 else len(response_stop_block)]
    stale_ok = (
        bool(stale_branch)
        and "UI_STOP_ACK_STALE" in stale_branch
        and "stopAccepted" not in stale_branch
        and "stopRejected" not in stale_branch
        and "failStop" not in stale_branch
        and "m_stopFailed" not in stale_branch
        and "m_stopFailureTimer" not in stale_branch
        and "m_ready" not in stale_branch
        and response_stop_block.index("UI_STOP_ACK_STALE") < response_stop_block.index("failStop(")
    )
    check(
        "C19",
        "(b24-A) 迟到/不配对应答整条忽略，不确认、不拒绝、不停锁定窗、不改就绪位",
        stale_ok,
        "忽略分支长度=%d；含 UI_STOP_ACK_STALE=%s；分支内无 accepted/rejected/锁定窗/ready 操作=%s"
        % (
            len(stale_branch.splitlines()),
            "UI_STOP_ACK_STALE" in stale_branch,
            stale_branch != "" and "stopAccepted" not in stale_branch
            and "m_stopFailed" not in stale_branch and "m_ready" not in stale_branch,
        ),
    )

    # C20 (b24-B) 方向键成员化 + 统一判据 + 三处调用 + 续期收紧
    actual_body = function_body(mw_cpp, "void MainWindow::selectActualMode()")
    sim_body = function_body(mw_cpp, "void MainWindow::selectSimulationMode()")
    readiness_body = function_body(mw_cpp, "void MainWindow::updateControllerReadiness")
    axis_body = function_body(mw_cpp, "void MainWindow::applyAxisButtons()")
    axis_ok = (
        all(("QPushButton *m_%sButton = nullptr;" % name) in mw_h
            for name in ("aForward", "aReverse", "bForward", "bReverse"))
        and "void applyAxisButtons();" in mw_h
        and bool(axis_body)
        and "m_controller == m_realController" in axis_body
        and "m_realController->isReady()" in axis_body
        and "endHold()" in axis_body
        and "applyAxisButtons();" in actual_body
        and "applyAxisButtons();" in sim_body
        and "applyAxisButtons();" in readiness_body
        and "!m_service->isReady()" in mw_cpp
    )
    check(
        "C20",
        "(b24-B) 四个方向键成员化；applyAxisButtons 按“实际模式+已就绪”统一切换；三处调用；续期加就绪守卫",
        axis_ok,
        "头文件四成员=%s；析出函数=%s；判据=%s；三处调用=%s/%s/%s；续期守卫=%s"
        % (
            all(("QPushButton *m_%sButton = nullptr;" % name) in mw_h
                for name in ("aForward", "aReverse", "bForward", "bReverse")),
            bool(axis_body),
            "m_controller == m_realController" in axis_body and "m_realController->isReady()" in axis_body,
            "applyAxisButtons();" in actual_body,
            "applyAxisButtons();" in sim_body,
            "applyAxisButtons();" in readiness_body,
            "!m_service->isReady()" in mw_cpp,
        ),
    )

    # C21 (b24-C) QSS 禁用态改灰，并覆盖左侧三个 ID 选择器按钮
    gray = "#7f8994"
    disabled_ids = ("aForwardButton", "aReverseButton", "bForwardButton",
                    "bReverseButton", "startButton", "reverseButton", "resetButton")
    qss_ok = (
        all(("#%s:disabled" % name) in mw_cpp for name in disabled_ids)
        and "#2a333d" in mw_cpp
        and gray in mw_cpp
        and "#dff7f1" not in mw_cpp
    )
    check(
        "C21",
        "(b24-C) QSS 把 7 个 ID 选择器的 :disabled 画成灰色，不再用启用色冒充禁用态",
        qss_ok,
        "7 条 :disabled 规则齐全=%s；灰色 #2a333d/#7f8994=%s；旧启用色 #dff7f1 已移除=%s"
        % (
            all(("#%s:disabled" % name) in mw_cpp for name in disabled_ids),
            "#2a333d" in mw_cpp and gray in mw_cpp,
            "#dff7f1" not in mw_cpp,
        ),
    )

    # C22 (b24-D) 新测试入口与用例齐全
    buttons_test = TESTS_DIR / "can-service" / "test_ui_buttons.cpp"
    buttons_pro = TESTS_DIR / "can-service" / "qt-ui-buttons.pro"
    buttons_text = read(buttons_test) if buttons_test.exists() else ""
    buttons_pro_text = read(buttons_pro) if buttons_pro.exists() else ""
    new_cases = ("lateAckAfterTimeoutDoesNotAccept",
                 "lateAckDoesNotClearNewPending")
    ui_cases = ("notReadyDisablesKeys", "readyEnablesAllSixKeys",
                "readinessLossDuringHoldReleases", "stopFailureLocksKeysForWindow",
                "simulationModeDisablesAxisKeys", "stylesheetPaintsDisabledStateGray")
    check(
        "C22",
        "(b24-D) 停止应答两例与界面按钮六例的测试入口、用例齐全",
        all(name in test_text for name in new_cases)
        and all(name in buttons_text for name in ui_cases)
        and "mainwindow.cpp" in buttons_pro_text
        and "widgets" in buttons_pro_text
        and "CAN_SERVICE_BACKEND" in buttons_pro_text,
        "test_stop_ack 新两例=%s；test_ui_buttons 六例=%s；qt-ui-buttons.pro 源文件/宏=%s"
        % (
            all(name in test_text for name in new_cases),
            all(name in buttons_text for name in ui_cases),
            "mainwindow.cpp" in buttons_pro_text and "CAN_SERVICE_BACKEND" in buttons_pro_text,
        ),
    )

    passed = sum(1 for item in results if item[2])
    failed = [item for item in results if not item[2]]
    header = [
        "b24-c01 Qt 停止应答配对与方向键禁用 静态断言",
        "生成时间：%s（本脚本只做源码文本检查，不编译、不连服务）" % run_time,
        "工程根：prototypes/can-service",
        "结论：%d/%d PASS%s" % (passed, len(results), "" if not failed else "，FAIL: " + ",".join(i[0] for i in failed)),
        "-" * 78,
    ]
    body = []
    for cid, title, ok, detail in results:
        body.append("[%s] %-4s %s" % ("PASS" if ok else "FAIL", cid, title))
        if detail:
            body.append("        %s" % detail)
    body.append("-" * 78)
    body.append("本脚本只查源码文本；真实编译与运行结果见 working/b24-c01/。")

    report = "\n".join(header + body) + "\n"
    print(report)
    if len(sys.argv) > 1:
        out = Path(sys.argv[1])
    else:
        out = ROOT / "build" / "check-stop-message.txt"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(report, encoding="utf-8")
    print("写入：%s" % out)
    return 0 if not failed else 1


if __name__ == "__main__":
    sys.exit(main())