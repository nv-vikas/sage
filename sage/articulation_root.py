# Copyright (c) 2025, NVIDIA CORPORATION.  All rights reserved.
#
# NVIDIA CORPORATION and its licensors retain all intellectual property
# and proprietary rights in and to this software, related documentation
# and any modifications thereto.  Any use, reproduction, disclosure or
# distribution of this software and related documentation without an express
# license agreement from NVIDIA CORPORATION is strictly prohibited.
#
# Articulation-root helpers adapted from Isaac Lab schema utilities (BSD-3-Clause).

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import omni.log
import omni.physx.scripts.utils as physx_utils
from pxr import PhysxSchema, Usd, UsdPhysics


@dataclass
class ArticulationRootPropertiesCfg:
    """PhysX articulation-root settings used by SAGE sim replay."""

    enabled_self_collisions: bool | None = None
    solver_position_iteration_count: int | None = None
    solver_velocity_iteration_count: int | None = None
    fix_root_link: bool | None = None


def _to_camel_case_cc(name: str) -> str:
    return "".join(part[:1].upper() + part[1:] for part in name.split("_") if part)


def _safe_set_attribute_on_usd_schema(schema_api: Usd.APISchemaBase, name: str, value: Any) -> None:
    if value is None:
        return
    attr_name = _to_camel_case_cc(name)
    attr = getattr(schema_api, f"Create{attr_name}Attr", None)
    if attr is None:
        omni.log.error(f"Attribute '{attr_name}' does not exist on prim '{schema_api.GetPath()}'.")
        raise TypeError(f"Attribute '{attr_name}' does not exist on prim '{schema_api.GetPath()}'.")
    attr().Set(value)


def _find_global_fixed_joint_prim(prim_path: str, stage: Usd.Stage) -> UsdPhysics.Joint | None:
    if not prim_path.startswith("/"):
        raise ValueError(f"Prim path '{prim_path}' is not global. It must start with '/'.")
    root = stage.GetPrimAtPath(prim_path)
    if not root.IsValid():
        raise ValueError(f"Prim at path '{prim_path}' is not valid.")
    for prim in Usd.PrimRange(root):
        joint_prim = UsdPhysics.Joint(prim)
        if not joint_prim:
            continue
        body_0_exist = joint_prim.GetBody0Rel().GetTargets() != []
        body_1_exist = joint_prim.GetBody1Rel().GetTargets() != []
        if not (body_0_exist and body_1_exist):
            return joint_prim
    return None


def modify_articulation_root_properties(
    prim_path: str,
    cfg: ArticulationRootPropertiesCfg,
    stage: Usd.Stage | None = None,
) -> bool:
    """Apply articulation-root PhysX settings without requiring Isaac Lab."""

    if stage is None:
        import omni.usd

        stage = omni.usd.get_context().get_stage()

    articulation_prim = stage.GetPrimAtPath(prim_path)
    if not articulation_prim.IsValid():
        raise ValueError(f"Prim path '{prim_path}' is not valid.")
    if not UsdPhysics.ArticulationRootAPI(articulation_prim):
        UsdPhysics.ArticulationRootAPI.Apply(articulation_prim)

    physx_articulation_api = PhysxSchema.PhysxArticulationAPI(articulation_prim)
    if not physx_articulation_api:
        physx_articulation_api = PhysxSchema.PhysxArticulationAPI.Apply(articulation_prim)

    fix_root_link = cfg.fix_root_link
    for attr_name, value in {
        "enabled_self_collisions": cfg.enabled_self_collisions,
        "solver_position_iteration_count": cfg.solver_position_iteration_count,
        "solver_velocity_iteration_count": cfg.solver_velocity_iteration_count,
    }.items():
        _safe_set_attribute_on_usd_schema(physx_articulation_api, attr_name, value)

    if fix_root_link is not None:
        existing_fixed_joint_prim = _find_global_fixed_joint_prim(prim_path, stage)
        if existing_fixed_joint_prim is not None:
            omni.log.info(
                f"Found an existing fixed joint for the articulation: '{prim_path}'. Setting it to: {fix_root_link}."
            )
            existing_fixed_joint_prim.GetJointEnabledAttr().Set(fix_root_link)
        elif fix_root_link:
            omni.log.info(f"Creating a fixed joint for the articulation: '{prim_path}'.")
            if not articulation_prim.HasAPI(UsdPhysics.RigidBodyAPI):
                raise NotImplementedError(
                    f"The articulation prim '{prim_path}' does not have the RigidBodyAPI applied."
                    " To create a fixed joint, SAGE needs the first rigid body link in the articulation tree."
                )
            physx_utils.createJoint(stage=stage, joint_type="Fixed", from_prim=None, to_prim=articulation_prim)

            parent_prim = articulation_prim.GetParent()
            UsdPhysics.ArticulationRootAPI.Apply(parent_prim)
            PhysxSchema.PhysxArticulationAPI.Apply(parent_prim)

            usd_articulation_api = UsdPhysics.ArticulationRootAPI(articulation_prim)
            for attr_name in usd_articulation_api.GetSchemaAttributeNames():
                attr = articulation_prim.GetAttribute(attr_name)
                parent_prim.GetAttribute(attr_name).Set(attr.Get())

            physx_articulation_api_src = PhysxSchema.PhysxArticulationAPI(articulation_prim)
            for attr_name in physx_articulation_api_src.GetSchemaAttributeNames():
                attr = articulation_prim.GetAttribute(attr_name)
                parent_prim.GetAttribute(attr_name).Set(attr.Get())

            articulation_prim.RemoveAPI(UsdPhysics.ArticulationRootAPI)
            articulation_prim.RemoveAPI(PhysxSchema.PhysxArticulationAPI)

    return True
