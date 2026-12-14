#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p build dist/scripts dist/profiles
name=HD2.RagdollOverhaul
uv run --no-project --python 3.12 --with ziglang==0.14.1 python -m ziglang cc \
  -target x86-windows-gnu -shared -std=c++17 -O2 -s -mstackrealign \
  -fno-rtti -fno-exceptions -ffp-contract=off -Wall -Wextra -Werror \
  -o "build/$name.dll" src/plugin.cpp -ladvapi32
cp "build/$name.dll" "dist/scripts/$name.asi"
cp "config/$name.ini" dist/scripts/

sed -e 's/^Mode=.*/Mode=1/' -e 's/^Trace=.*/Trace=2/' -e 's/^Seed=.*/Seed=42/' \
    -e 's/^BodyVariation=.*/BodyVariation=0/' -e 's/^ArmVariation=.*/ArmVariation=0/' \
    -e 's/^JointVariety=.*/JointVariety=0/' -e 's/^GravityPercent=.*/GravityPercent=100/' \
    -e 's/^HitForcePercent=.*/HitForcePercent=100/' -e 's/^GroundFriction=.*/GroundFriction=0/' \
    -e 's/^InertiaPercent=.*/InertiaPercent=100/' -e 's/^ReboundPercent=.*/ReboundPercent=100/' \
    -e 's/^RestDelayMs=.*/RestDelayMs=1000/' -e 's/^HandDrag=.*/HandDrag=0/' \
    -e 's/^HybridPercent=.*/HybridPercent=0/' -e 's/^JointResistance=.*/JointResistance=0/' \
    -e 's/^GripStrength=.*/GripStrength=0/' -e 's/^EuphoriaStrength=.*/EuphoriaStrength=0/' \
    -e 's/^StumbleStep=.*/StumbleStep=0/' -e 's/^BraceStrength=.*/BraceStrength=0/' \
    -e 's/^FootPlantMs=.*/FootPlantMs=0/' -e 's/^SelfCollision=.*/SelfCollision=0/' \
    -e 's/^ReactionMode=.*/ReactionMode=0/' \
  "config/$name.ini" >dist/profiles/observation.ini

sed -e 's/^Mode=.*/Mode=3/' \
    -e 's/^BodyVariation=.*/BodyVariation=55/' -e 's/^ArmVariation=.*/ArmVariation=45/' \
    -e 's/^JointVariety=.*/JointVariety=85/' -e 's/^GravityPercent=.*/GravityPercent=135/' \
    -e 's/^HitForcePercent=.*/HitForcePercent=55/' -e 's/^GroundFriction=.*/GroundFriction=85/' \
    -e 's/^InertiaPercent=.*/InertiaPercent=100/' -e 's/^ReboundPercent=.*/ReboundPercent=10/' \
    -e 's/^RestDelayMs=.*/RestDelayMs=2400/' -e 's/^HandDrag=.*/HandDrag=45/' \
    -e 's/^HybridPercent=.*/HybridPercent=0/' -e 's/^HandoffPercent=.*/HandoffPercent=30/' \
    -e 's/^MotionCarry=.*/MotionCarry=90/' -e 's/^JointResistance=.*/JointResistance=55/' \
    -e 's/^RelaxMs=.*/RelaxMs=650/' -e 's/^GripStrength=.*/GripStrength=95/' \
    -e 's/^GripMs=.*/GripMs=900/' -e 's/^EuphoriaStrength=.*/EuphoriaStrength=95/' \
    -e 's/^StumbleStep=.*/StumbleStep=85/' -e 's/^BraceStrength=.*/BraceStrength=90/' \
    -e 's/^FootPlantMs=.*/FootPlantMs=440/' -e 's/^SelfCollision=.*/SelfCollision=1/' \
    -e 's/^ReactionMode=.*/ReactionMode=3/' -e 's/^ReactionStrength=.*/ReactionStrength=90/' \
    -e 's/^ReactionMs=.*/ReactionMs=3900/' -e 's/^Trace=.*/Trace=2/' \
  "config/$name.ini" >dist/profiles/expressif.ini
