package com.team581.trailblazer3.demo;

import com.team581.trailblazer3.AlignPath;
import com.team581.trailblazer3.Trailblazer;
import com.team581.trailblazer3.field.Field2025;
import com.team581.trailblazer3.field.FieldGeometry;
import java.util.List;

/** 2025 reef auto align, for trying the align preview on the 2025 field. No robot uses it. */
public enum ReefAlignDemo2025 {
  /** Coral on a branch: twelve targets, A to L. */
  BRANCH(
      Trailblazer.segment("reef-branch")
          .through(-0.9, 0.0)
          .within(0.25)
          .waitAt(-0.3, 0.0, 0.0)
          .stopAt(0.0, 0.0, 0.0)
          .alignAt(Field2025.reefPoses(0.47, -1, 1))),
  /** Algae off the middle of a face: six targets. */
  ALGAE(
      Trailblazer.segment("reef-algae")
          .through(-1.0, 0.0)
          .within(0.25)
          .waitAt(-0.45, 0.0, 0.0)
          .stopAt(0.0, 0.0, 0.0)
          .alignAt(Field2025.reefPoses(0.47, 0)));

  /** Tells the preview which field these targets are on. */
  static final FieldGeometry FIELD = Field2025.FIELD_2025;

  final List<AlignPath> targets;

  ReefAlignDemo2025(List<AlignPath> targets) {
    this.targets = targets;
  }
}
