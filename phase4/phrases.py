"""The sentences in phrases.txt: used by to_lerobot.py, so that every recorded flight is learned with many sentences, not just the one that was typed.
   python3 phrases.py          shows how each sentence is understood by the commander (run this after adding your own)"""
import os, random
HERE = os.path.dirname(os.path.abspath(__file__))
ORD = ["ground", "first", "second", "third", "fourth"]; NUM = ["zero", "one", "two", "three", "four"]


def load(path=f"{HERE}/phrases.txt"):
    out, part = {}, None
    for line in open(path):
        if not (line := line.strip()) or line.startswith("#"): continue
        if line.startswith("["): part = out.setdefault(line.strip("[] "), [])
        elif part is None: raise SystemExit(f"phrases.txt: '{line}' stands above the first [search] or [home]")
        else: part.append(line)
    return out


def floor_names(k): return [f"floor {k}", f"the {ORD[k]} floor", f"level {k}", f"floor {NUM[k]}"]


def pick(phrases, command, floor, rng=random):
    """A random sentence for this command, or None when phrases.txt has none for it."""
    if not phrases.get(command): return None
    s = rng.choice(phrases[command]); return s.replace("{floor}", rng.choice(floor_names(floor))) if "{floor}" in s else s


if __name__ == "__main__":
    import sys; sys.path[:0] = [f"{HERE}/../phase3", f"{HERE}/../building"]; from commander import understand
    bad = 0
    for command, lines in load().items():
        for s in lines:
            if command == "search" and "{floor}" not in s: print(f"  NO FLOOR        {s}      <- write {{floor}} where the floor belongs"); bad += 1; continue
            if command != "search" and "{floor}" in s: print(f"  WRONG PLACE     {s}      <- a sentence with a floor belongs under [search], above [home]"); bad += 1; continue
            wrong = [t for k in range(5) for n in floor_names(k) if (got := understand(t := s.replace("{floor}", n), 5)) != (command, [k] if command == "search" else None)]
            print(f"  {'ok            ' if not wrong else 'NOT UNDERSTOOD'}  {s}" + (f"      (e.g. '{wrong[0]}' -> {understand(wrong[0], 5)[0]})" if wrong else "")); bad += bool(wrong)
    print("all sentences are understood" if not bad else f"{bad} sentence(s) to fix: send them to the word check in phase3/commander.py, understand()")
