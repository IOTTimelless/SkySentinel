"""SkySentinel multi-agent verified delivery workflow.

Orchestrates isolated roles via run_workflow:
  1. QA Designer: defines acceptance cases and executable E2E probe script.
  2. Implementer: implements code changes and runs incremental build + L0/L1/L2.
  3. Sim Verifier (independent, read-only on business code) + Code Reviewer (parallel):
     runs scripts/verify_e2e_workflow.py with isolated ROS/Gazebo/GCS and audits git diff.
  4. Coordinator Gate: rejects any missing evidence, FAIL, BLOCKED, or blocking review issue
     and loops back to Implementer up to max_rounds before escalating to user.
"""
import json
from datetime import datetime

ALLOWED_MODELS = {"inherit", "flash_lite", "flash", "pro"}

task = (args.get("task") or "").strip()
if not task:
    raise ValueError("args['task'] is required.")

profile = args.get("profile") or "zone_c_inspection"
build_packages = (args.get("build_packages") or "").strip()
require_sim = bool(args.get("require_sim", True))
max_rounds = max(1, int(args.get("max_rounds", 2)))
sim_duration_s = float(args.get("sim_duration_s", 30.0))
reasoning_model = (args.get("reasoning_model") or "inherit").strip()
execution_model = (args.get("execution_model") or "flash").strip()
if reasoning_model not in ALLOWED_MODELS:
    raise ValueError(f"Unsupported reasoning_model={reasoning_model!r}; expected one of {sorted(ALLOWED_MODELS)}")
if execution_model not in ALLOWED_MODELS:
    raise ValueError(f"Unsupported execution_model={execution_model!r}; expected one of {sorted(ALLOWED_MODELS)}")
run_prefix = args.get("run_id") or f"wf_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
probe_path = f"logs/verify/{run_prefix}/qa_probe.py"

QA_SCHEMA = {
    "type": "object",
    "properties": {
        "acceptance_criteria": {"type": "array", "items": {"type": "string"}},
        "probe_script_path": {"type": "string"},
        "probe_cmd": {"type": "string"},
        "unit_test_expectations": {"type": "array", "items": {"type": "string"}},
        "notes": {"type": "string"},
    },
    "required": ["acceptance_criteria", "probe_script_path", "probe_cmd", "unit_test_expectations"],
}

IMPL_SCHEMA = {
    "type": "object",
    "properties": {
        "summary": {"type": "string"},
        "changed_files": {"type": "array", "items": {"type": "string"}},
        "build_packages_used": {"type": "string"},
        "self_check_notes": {"type": "string"},
    },
    "required": ["summary", "changed_files", "self_check_notes"],
}

VERIFIER_SCHEMA = {
    "type": "object",
    "properties": {
        "verdict": {"type": "string", "enum": ["PASS", "FAIL", "BLOCKED"]},
        "report_json_path": {"type": "string"},
        "report_md_path": {"type": "string"},
        "failed_stages": {"type": "array", "items": {"type": "string"}},
        "evidence_summary": {"type": "string"},
        "actionable_failures": {"type": "array", "items": {"type": "string"}},
    },
    "required": [
        "verdict",
        "report_json_path",
        "report_md_path",
        "failed_stages",
        "evidence_summary",
        "actionable_failures",
    ],
}

REVIEW_SCHEMA = {
    "type": "object",
    "properties": {
        "verdict": {"type": "string", "enum": ["APPROVE", "CHANGES_REQUESTED"]},
        "blocking_issues": {"type": "array", "items": {"type": "string"}},
        "non_blocking_notes": {"type": "array", "items": {"type": "string"}},
    },
    "required": ["verdict", "blocking_issues", "non_blocking_notes"],
}

phase("1. Independent QA Test Design")
qa_plan = await agent(
    f"""You are the independent QA Designer for SkySentinel.
Do NOT edit any production source code under drone_ws/ or apps/.

Task requirement:
{task}

Target simulation profile: {profile}
Require real isolated simulation run: {require_sim}

Your job:
1. Inspect the relevant interfaces, configs, and existing tests in the repo to understand real runtime behavior.
2. Define concrete, objective acceptance criteria (no vague claims).
3. Write an executable Python verification probe script to `{probe_path}` (create parent dirs as needed).
   - The probe runs inside `skysentinel-dev` while the isolated simulation is active.
   - Environment variables already exported for the probe: `ROS_DOMAIN_ID`, `GCS_PORT`, `GAZEBO_MASTER_URI`, `VERIFY_EVIDENCE_DIR`, `VERIFY_RUNTIME_DIR`.
   - The probe must verify real end-to-end runtime behavior (e.g., `/api/health`, ROS 2 nodes/topics/services, or triggering and checking the target behavior) and exit 0 ONLY if all hard assertions pass; otherwise print clear diagnostics and exit non-zero.
   - Do not use Ground Truth as control/perception input; do not mock away the real system under test.
4. Return `probe_cmd` (e.g. `python3 {probe_path}`) and structured acceptance criteria.""",
    schema=QA_SCHEMA,
    role="QA Designer",
    model=reasoning_model,
)
log("QA plan ready:", qa_plan["probe_script_path"])

implementer = agent(
    f"""You are the Implementer for SkySentinel.
Follow AGENTS.md strictly:
- Respect architecture boundaries (Mission -> Navigation -> Motion -> PX4/Gazebo, Perception never uses GT, enable_real_control stays false).
- Protect unrelated uncommitted changes in the working tree.
- NEVER modify `{qa_plan["probe_script_path"]}` or weaken/delete existing tests to make checks pass.
- NEVER run git commit or git push.
- After code edits, run incremental build if needed and verify L0/L1 before finishing your turn.""",
    role="Implementer",
    model=reasoning_model,
)

final_status = "ESCALATE_TO_USER"
history = []
feedback = ""

for round_idx in range(1, max_rounds + 1):
    phase(f"2.{round_idx} Implementation (Round {round_idx}/{max_rounds})")
    if round_idx == 1:
        impl_prompt = f"""Implement the following task cleanly and minimally:
{task}

Expected unit/integration coverage from QA:
{json.dumps(qa_plan["unit_test_expectations"], ensure_ascii=False, indent=2)}

Acceptance criteria that independent simulation verification will check:
{json.dumps(qa_plan["acceptance_criteria"], ensure_ascii=False, indent=2)}

Suggested build packages (if relevant): {build_packages or "(determine from changed packages)"}
Finish with a concise summary, list of changed files, and build_packages_used."""
    else:
        impl_prompt = f"""Independent verification or code review rejected Round {round_idx - 1}.
Fix ALL reported issues cleanly without weakening tests or safety gates:

{feedback}

Re-check L0/L1 locally after your fix and report changed files and build_packages_used."""

    impl_res = await implementer(impl_prompt, IMPL_SCHEMA)
    pkgs_for_build = (impl_res.get("build_packages_used") or build_packages).strip()
    log(f"Round {round_idx} implementation done; changed: {impl_res['changed_files']}")

    phase(f"3.{round_idx} Independent Verification & Code Review (Round {round_idx}/{max_rounds})")
    verify_run_id = f"{run_prefix}_r{round_idx}"
    build_flag = f"--build-packages {pkgs_for_build}" if pkgs_for_build else ""
    sim_flag = (
        f"--run-sim --profile {profile} --sim-duration-s {sim_duration_s} "
        f"--probe-cmd {json.dumps(qa_plan['probe_cmd'])}"
        if require_sim
        else ""
    )
    verify_cmd = (
        f"python3 scripts/verify_e2e_workflow.py "
        f"--run-id {verify_run_id} {build_flag} --tiers L0,L1,L2 {sim_flag}"
    ).strip()

    verifier_agent = agent(
        f"""You are the independent Sim Verifier for SkySentinel.
STRICT RULE: You are READ-ONLY with respect to all business code and tests. Do NOT edit any source files.

Run the exact isolated verification command:
`{verify_cmd}`

Then:
1. Read the generated `report.json` and `report.md` under `logs/verify/{verify_run_id}/`.
2. If any stage failed or was blocked, inspect the corresponding `stage_*.log` to extract concrete root-cause evidence (error lines, exit codes, missing topics/nodes).
3. Verify that `sim_stop` succeeded when `--run-sim` was enabled (no leaked simulation processes).
4. Return structured verdict strictly matching the real report (`PASS` only if every required stage including sim stages is `PASS`).""",
        schema=VERIFIER_SCHEMA,
        role=f"Sim Verifier R{round_idx}",
        model=execution_model,
    )

    reviewer_agent = agent(
        f"""You are the independent Code Reviewer for SkySentinel.
STRICT RULE: Read-only review. Do NOT modify any files.

Inspect `git status --short` and `git diff` for files changed in this task:
{json.dumps(impl_res["changed_files"], ensure_ascii=False)}

Check against AGENTS.md and task requirements:
{task}

Specifically check for blocking issues:
1. Architecture boundary violations (Mission publishing /planning/pos_cmd or /fmu/in/*, Perception using GT, formal package importing scripts/).
2. Weakened/deleted tests, bypassed fail-closed checks, or `enable_real_control` set to true.
3. Unhandled errors, race conditions, resource/process leaks, or accidental corruption of unrelated uncommitted files.
Return `APPROVE` only if there are zero blocking issues.""",
        schema=REVIEW_SCHEMA,
        role=f"Code Reviewer R{round_idx}",
        model=reasoning_model,
    )

    verify_res, review_res = await parallel(
        [verifier_agent, reviewer_agent],
        lambda a: a,
    )

    round_record = {
        "round": round_idx,
        "implementation": impl_res,
        "verification": verify_res,
        "review": review_res,
    }
    history.append(round_record)
    log(
        f"Round {round_idx} gate: verify={verify_res['verdict']} "
        f"review={review_res['verdict']} report={verify_res['report_md_path']}"
    )

    gate_passed = (
        verify_res["verdict"] == "PASS"
        and review_res["verdict"] == "APPROVE"
        and len(verify_res["failed_stages"]) == 0
        and len(review_res["blocking_issues"]) == 0
    )
    if gate_passed:
        final_status = "READY_FOR_DELIVERY"
        break

    feedback = json.dumps(
        {
            "verification_verdict": verify_res["verdict"],
            "report_md_path": verify_res["report_md_path"],
            "failed_stages": verify_res["failed_stages"],
            "actionable_failures": verify_res["actionable_failures"],
            "evidence_summary": verify_res["evidence_summary"],
            "review_blocking_issues": review_res["blocking_issues"],
        },
        ensure_ascii=False,
        indent=2,
    )

del implementer

phase("4. Final Coordinator Summary")
result = {
    "final_status": final_status,
    "rounds_executed": len(history),
    "max_rounds": max_rounds,
    "reasoning_model": reasoning_model,
    "execution_model": execution_model,
    "qa_plan": qa_plan,
    "rounds": history,
}
print(json.dumps(result, ensure_ascii=False, indent=2))
