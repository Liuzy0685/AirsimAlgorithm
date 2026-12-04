"""Summarize observational route-time comparisons; no simulator connection."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path


def summarize(lines):
    statuses, rejection_reasons, models = Counter(), Counter(), Counter()
    preview_lengths = []
    baseline_policies, recommendation_kinds = Counter(), Counter()
    latencies, suggestions, savings = [], [], []
    malformed = changed = records = compared = non_reference = 0
    for line in lines:
        if 'route_time_shadow ' not in line and not line.lstrip().startswith('{'):
            continue
        try:
            record = json.loads(line[line.index('{'):])
            if not isinstance(record, dict) or not isinstance(record.get('status'), str):
                raise ValueError('invalid record')
        except (ValueError, TypeError):
            malformed += 1
            continue
        records += 1
        statuses[record['status']] += 1
        models[record.get('cost_model', 'legacy_unspecified')] += 1
        preview = record.get('preview_arc_length_m')
        if type(preview) in (int,float) and math.isfinite(preview):
            preview_lengths.append(preview)
        changed += record.get('execution_changed') is not False
        latency = record.get('compute_ms')
        if type(latency) in (float, int) and math.isfinite(latency) and latency >= 0:
            latencies.append(latency)
        for estimate in record.get('estimates', {}).values():
            if not estimate.get('complete'):
                rejection_reasons[estimate.get('reason', 'missing')] += 1
        if record['status'] != 'compared':
            continue  # Partial comparisons never count as recommendations.
        compared += 1
        baseline_policies[record.get('baseline_policy','legacy_unspecified')] += 1
        recommendation_kinds[record.get('recommendation_kind','legacy_unspecified')] += 1
        winner = record.get('recommended')
        if winner and winner != record.get('reference','reference'):
            non_reference += 1
            if len(suggestions) < 20:
                suggestions.append(record)
            saving = record.get('estimated_saving_s')
            if type(saving) in (float, int) and math.isfinite(saving):
                savings.append(saving)
    latencies.sort()
    return dict(records=records, malformed=malformed, statuses=dict(statuses),
        execution_change_or_missing_flag_count=changed,
        complete_comparisons=compared, non_reference_recommendations=non_reference,
        cost_models=dict(models), baseline_policies=dict(baseline_policies),
        recommendation_kinds=dict(recommendation_kinds),
        preview_length_mean_m=sum(preview_lengths)/len(preview_lengths) if preview_lengths else None,
        preview_length_max_m=max(preview_lengths) if preview_lengths else None,
        rejection_reasons=dict(rejection_reasons),
        compute_p95_ms=latencies[max(0, math.ceil(.95 * len(latencies)) - 1)] if latencies else None,
        compute_max_ms=max(latencies) if latencies else None,
        mean_estimated_saving_s=sum(savings) / len(savings) if savings else None,
        recommendation_examples=suggestions,
        limitation='Local geometric proposals and approximate cost, not measured speedup or flight commands')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--log-file', type=Path, required=True)
    parser.add_argument('--output-json', type=Path, required=True)
    args = parser.parse_args()
    with args.log_file.open(encoding='utf-8', errors='replace') as stream:
        report = summarize(stream)
    args.output_json.parent.mkdir(parents=True, exist_ok=True)
    args.output_json.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    print(json.dumps({k: v for k, v in report.items() if k != 'recommendation_examples'}, ensure_ascii=False))


if __name__ == '__main__':
    main()
