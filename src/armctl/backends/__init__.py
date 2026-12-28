"""Vendor adapters. Each implements core.base.RobotArm and imports its vendor
SDK *lazily* so a missing SDK only errors when that backend is actually used."""
