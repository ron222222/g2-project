#!/usr/bin/env python3
"""Read-only recovery adapter for G2 right O10 pose validation.
No GDK control API is invoked; requires an exported real joint-state JSON.
"""
import json, math, sys
from pathlib import Path
from datetime import datetime, timezone
BLOCKERS = ["O10_PRODUCT_PREPARE_TARGET_NOT_VERIFIED", "O10_GRASP_RELEASE_NOT_VERIFIED", "O10_TOOL_TCP_AND_APPROACH_CLEARANCE_NOT_VERIFIED", "90_TO_93_LIVE_DATA_HANDOFF_NOT_VALIDATED"]
ROOT = Path(__file__).resolve().parent
OUT = ROOT / "reports" / "04_o10" / "product_prepare"

def evaluate(source):
    result = {"version":"92_v7_readonly_recovery", "status":"HARD_BLOCKED", "verification":"CODE_EXISTS_NOT_VALIDATED", "may_issue_motion":False, "may_start_arm_approach":False, "motion_commands_sent":0, "blockers":BLOCKERS, "source":str(source), "checks":{}, "joints":[]}
    try:
        payload = json.loads(source.read_text(encoding="utf-8"))
        joints = payload.get("joints")
        if not isinstance(joints,list) or len(joints)!=10: raise ValueError("Expected exactly 10 joints in joints array")
        names=[]
        for j in joints:
            if not isinstance(j,dict): raise ValueError("Joint must be object")
            name=j.get("name")
            position=j.get("position_rad")
            if not isinstance(name,str) or not name.strip(): raise ValueError("Missing joint name")
            if isinstance(position,bool) or not isinstance(position,(int,float)) or not math.isfinite(position): raise ValueError("Invalid position_rad")
            names.append(name.strip())
        if len(set(names))!=10: raise ValueError("Duplicate joint names")
        result["joints"]=[{"name_raw":j["name"],"name":j["name"].strip(),"position_rad":j["position_rad"]} for j in joints]
        result["checks"]["ten_unique_finite_joints"]=True
        result["checks"]["joint_order_verified"]=False
        result["verification"]="OFFLINE_CAPTURE_PARSED"
        result["note"]="Joint order, hardware provenance, freshness, errors, and target remain unverified."
    except (OSError, ValueError, TypeError, json.JSONDecodeError) as exc:
        result["checks"]["input_valid"]=False
        result["error"]=str(exc)
    return result

def main():
    print("92 v7 READ ONLY | 1 IMPORT JOINT JSON | 0 EXIT")
    while True:
        choice=input("Choice: ").strip()
        if choice=="0": print("EXIT WITHOUT MOTION"); return
        if choice!="1": print("Choose 1 or 0"); continue
        path=Path(input("Absolute path to exported O10 joint JSON: ").strip()).expanduser()
        report=evaluate(path)
        OUT.mkdir(parents=True,exist_ok=True)
        dest=OUT / ("92_o10_pose_validation_v7_report_"+datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S_%f")+".json")
        dest.write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding="utf-8")
        print("Status:",report["status"],"Verification:",report["verification"])
        print("Report:",dest)
        print("No motion commands sent")
if __name__=="__main__": main()
