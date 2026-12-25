import type * as THREE from "three";

export interface StageModel {
  readonly root: THREE.Group;
  readonly halfExtents: readonly [number, number, number];
  readonly centerOffset: readonly [number, number, number];
}
