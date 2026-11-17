// Generated from dual_arm_cleaner.urdf; URDF coordinates and meters preserved.
// Load after Three.js using home.html?robot=robots/robot_dual_arm_cleaner.js
robot = {
  "name": "dual_arm_cleaner",
  "origin": {
    "xyz": [
      0,
      0,
      0
    ],
    "rpy": [
      0,
      0,
      0
    ]
  },
  "base": "base_link",
  "links_geom_imported": true,
  "links": {
    "base_link": {},
    "chassis_link": {
      "visual": {
        "origin": {
          "xyz": [
            0.0,
            0.0,
            0.0
          ],
          "rpy": [
            0.0,
            0.0,
            0.0
          ]
        },
        "geometry": {
          "type": "cylinder",
          "radius": 0.15,
          "length": 0.06
        },
        "material": {
          "rgba": [
            0.15,
            0.35,
            0.65,
            1.0
          ]
        }
      }
    },
    "left_arm_link": {
      "visual": {
        "origin": {
          "xyz": [
            0.0,
            0.0,
            0.0
          ],
          "rpy": [
            0.0,
            0.0,
            0.0
          ]
        },
        "geometry": {
          "type": "box",
          "size": [
            0.02,
            0.1,
            0.02
          ]
        },
        "material": {
          "rgba": [
            0.95,
            0.5,
            0.1,
            1.0
          ]
        }
      }
    },
    "left_pusher_link": {
      "visual": {
        "origin": {
          "xyz": [
            0.0,
            0.0,
            0.0
          ],
          "rpy": [
            0.0,
            0.0,
            0.0
          ]
        },
        "geometry": {
          "type": "box",
          "size": [
            0.06,
            0.01,
            0.04
          ]
        },
        "material": {
          "rgba": [
            0.95,
            0.5,
            0.1,
            1.0
          ]
        }
      }
    },
    "right_arm_link": {
      "visual": {
        "origin": {
          "xyz": [
            0.0,
            0.0,
            0.0
          ],
          "rpy": [
            0.0,
            0.0,
            0.0
          ]
        },
        "geometry": {
          "type": "box",
          "size": [
            0.02,
            0.1,
            0.02
          ]
        },
        "material": {
          "rgba": [
            0.2,
            0.7,
            0.35,
            1.0
          ]
        }
      }
    },
    "right_pusher_link": {
      "visual": {
        "origin": {
          "xyz": [
            0.0,
            0.0,
            0.0
          ],
          "rpy": [
            0.0,
            0.0,
            0.0
          ]
        },
        "geometry": {
          "type": "box",
          "size": [
            0.06,
            0.01,
            0.04
          ]
        },
        "material": {
          "rgba": [
            0.2,
            0.7,
            0.35,
            1.0
          ]
        }
      }
    },
    "left_lift_link": {
      "visual": {
        "origin": {
          "xyz": [
            0.0,
            0.0,
            0.0
          ],
          "rpy": [
            0.0,
            0.0,
            0.0
          ]
        },
        "geometry": {
          "type": "box",
          "size": [
            0.012,
            0.012,
            0.012
          ]
        },
        "material": {
          "rgba": [
            0.55,
            0.6,
            0.65,
            1
          ]
        }
      }
    },
    "left_slide_link": {
      "visual": {
        "origin": {
          "xyz": [
            0.0,
            0.0,
            -0.01
          ],
          "rpy": [
            0.0,
            0.0,
            0.0
          ]
        },
        "geometry": {
          "type": "box",
          "size": [
            0.03,
            0.012,
            0.02
          ]
        },
        "material": {
          "rgba": [
            0.55,
            0.6,
            0.65,
            1
          ]
        }
      }
    },
    "left_support_foot": {
      "visual": {
        "origin": {
          "xyz": [
            0.0,
            0.0,
            0.0
          ],
          "rpy": [
            0.0,
            0.0,
            0.0
          ]
        },
        "geometry": {
          "type": "box",
          "size": [
            0.03,
            0.025,
            0.008
          ]
        },
        "material": {
          "rgba": [
            0.55,
            0.6,
            0.65,
            1
          ]
        }
      }
    },
    "right_lift_link": {
      "visual": {
        "origin": {
          "xyz": [
            0.0,
            0.0,
            0.0
          ],
          "rpy": [
            0.0,
            0.0,
            0.0
          ]
        },
        "geometry": {
          "type": "box",
          "size": [
            0.012,
            0.012,
            0.012
          ]
        },
        "material": {
          "rgba": [
            0.55,
            0.6,
            0.65,
            1
          ]
        }
      }
    },
    "right_slide_link": {
      "visual": {
        "origin": {
          "xyz": [
            0.0,
            0.0,
            -0.01
          ],
          "rpy": [
            0.0,
            0.0,
            0.0
          ]
        },
        "geometry": {
          "type": "box",
          "size": [
            0.03,
            0.012,
            0.02
          ]
        },
        "material": {
          "rgba": [
            0.55,
            0.6,
            0.65,
            1
          ]
        }
      }
    },
    "right_support_foot": {
      "visual": {
        "origin": {
          "xyz": [
            0.0,
            0.0,
            0.0
          ],
          "rpy": [
            0.0,
            0.0,
            0.0
          ]
        },
        "geometry": {
          "type": "box",
          "size": [
            0.03,
            0.025,
            0.008
          ]
        },
        "material": {
          "rgba": [
            0.55,
            0.6,
            0.65,
            1
          ]
        }
      }
    }
  },
  "joints": {
    "chassis_mount": {
      "parent": "base_link",
      "child": "chassis_link",
      "type": "fixed",
      "origin": {
        "xyz": [
          0.0,
          0.0,
          0.075
        ],
        "rpy": [
          0.0,
          0.0,
          0.0
        ]
      },
      "axis": [
        1.0,
        0.0,
        0.0
      ],
      "angle": 0
    },
    "left_extension": {
      "parent": "base_link",
      "child": "left_arm_link",
      "type": "prismatic",
      "origin": {
        "xyz": [
          0.0,
          0.075,
          0.025
        ],
        "rpy": [
          0.0,
          0.0,
          0.0
        ]
      },
      "axis": [
        0.0,
        1.0,
        0.0
      ],
      "angle": 0,
      "limit": {
        "lower": 0.0,
        "upper": 0.1,
        "effort": 10.0,
        "velocity": 0.05
      }
    },
    "left_pusher_mount": {
      "parent": "left_arm_link",
      "child": "left_pusher_link",
      "type": "fixed",
      "origin": {
        "xyz": [
          0.0,
          0.055,
          0.0
        ],
        "rpy": [
          0.0,
          0.0,
          0.0
        ]
      },
      "axis": [
        1.0,
        0.0,
        0.0
      ],
      "angle": 0
    },
    "right_extension": {
      "parent": "base_link",
      "child": "right_arm_link",
      "type": "prismatic",
      "origin": {
        "xyz": [
          0.0,
          -0.075,
          0.025
        ],
        "rpy": [
          0.0,
          0.0,
          0.0
        ]
      },
      "axis": [
        0.0,
        -1.0,
        0.0
      ],
      "angle": 0,
      "limit": {
        "lower": 0.0,
        "upper": 0.1,
        "effort": 10.0,
        "velocity": 0.05
      }
    },
    "right_pusher_mount": {
      "parent": "right_arm_link",
      "child": "right_pusher_link",
      "type": "fixed",
      "origin": {
        "xyz": [
          0.0,
          -0.055,
          0.0
        ],
        "rpy": [
          0.0,
          0.0,
          0.0
        ]
      },
      "axis": [
        1.0,
        0.0,
        0.0
      ],
      "angle": 0
    },
    "left_lift_joint": {
      "parent": "base_link",
      "child": "left_lift_link",
      "type": "prismatic",
      "origin": {
        "xyz": [
          0.07,
          0.06,
          0.035
        ],
        "rpy": [
          0.0,
          0.0,
          0.0
        ]
      },
      "axis": [
        0.0,
        0.0,
        -1.0
      ],
      "angle": 0,
      "limit": {
        "lower": 0.0,
        "upper": 0.05,
        "effort": 20.0,
        "velocity": 0.02
      }
    },
    "left_slide_joint": {
      "parent": "left_lift_link",
      "child": "left_slide_link",
      "type": "prismatic",
      "origin": {
        "xyz": [
          0.0,
          0.0,
          0.0
        ],
        "rpy": [
          0.0,
          0.0,
          0.0
        ]
      },
      "axis": [
        1.0,
        0.0,
        0.0
      ],
      "angle": 0,
      "limit": {
        "lower": 0.0,
        "upper": 0.08,
        "effort": 20.0,
        "velocity": 0.04
      }
    },
    "left_support_foot_mount": {
      "parent": "left_slide_link",
      "child": "left_support_foot",
      "type": "fixed",
      "origin": {
        "xyz": [
          0.0,
          0.0,
          -0.024
        ],
        "rpy": [
          0.0,
          0.0,
          0.0
        ]
      },
      "axis": [
        1.0,
        0.0,
        0.0
      ],
      "angle": 0
    },
    "right_lift_joint": {
      "parent": "base_link",
      "child": "right_lift_link",
      "type": "prismatic",
      "origin": {
        "xyz": [
          0.07,
          -0.06,
          0.035
        ],
        "rpy": [
          0.0,
          0.0,
          0.0
        ]
      },
      "axis": [
        0.0,
        0.0,
        -1.0
      ],
      "angle": 0,
      "limit": {
        "lower": 0.0,
        "upper": 0.05,
        "effort": 20.0,
        "velocity": 0.02
      }
    },
    "right_slide_joint": {
      "parent": "right_lift_link",
      "child": "right_slide_link",
      "type": "prismatic",
      "origin": {
        "xyz": [
          0.0,
          0.0,
          0.0
        ],
        "rpy": [
          0.0,
          0.0,
          0.0
        ]
      },
      "axis": [
        1.0,
        0.0,
        0.0
      ],
      "angle": 0,
      "limit": {
        "lower": 0.0,
        "upper": 0.08,
        "effort": 20.0,
        "velocity": 0.04
      }
    },
    "right_support_foot_mount": {
      "parent": "right_slide_link",
      "child": "right_support_foot",
      "type": "fixed",
      "origin": {
        "xyz": [
          0.0,
          0.0,
          -0.024
        ],
        "rpy": [
          0.0,
          0.0,
          0.0
        ]
      },
      "axis": [
        1.0,
        0.0,
        0.0
      ],
      "angle": 0
    }
  },
  "endeffector": {
    "frame": "left_pusher_mount",
    "position": [
      [
        0
      ],
      [
        0
      ],
      [
        0
      ],
      [
        1
      ]
    ]
  }
};

// Imported mode uses mesh objects, retaining each link's material color.
links_geom = {};
(function () {
    function originMatrix(o) {
        var q = new THREE.Quaternion().setFromEuler(new THREE.Euler(o.rpy[0],o.rpy[1],o.rpy[2],"ZYX"));
        return new THREE.Matrix4().compose(new THREE.Vector3(o.xyz[0],o.xyz[1],o.xyz[2]),q,new THREE.Vector3(1,1,1));
    }
    Object.keys(robot.links).forEach(function (name) {
        var v=robot.links[name].visual, geometry, material;
        if (!v) {
            // A single invisible point keeps KinEval's base bounding box finite.
            geometry=new THREE.Geometry(); geometry.vertices.push(new THREE.Vector3());
            material=new THREE.MeshBasicMaterial({visible:false});
        } else {
            var g=v.geometry;
            if (g.type === "box") geometry=new THREE.BoxGeometry(g.size[0],g.size[1],g.size[2]);
            else {
                geometry=new THREE.CylinderGeometry(g.radius,g.radius,g.length,48);
                // Three.js cylinders point along Y; URDF cylinders point along Z.
                geometry.applyMatrix(new THREE.Matrix4().makeRotationX(Math.PI/2));
            }
            geometry.applyMatrix(originMatrix(v.origin));
            var c=v.material.rgba;
            material=new THREE.MeshLambertMaterial({color:new THREE.Color(c[0],c[1],c[2]),transparent:c[3]<1,opacity:c[3]});
        }
        links_geom[name]=new THREE.Mesh(geometry,material);
        robot.links[name].children=[];
    });
    Object.keys(robot.joints).forEach(function (name) {
        var j=robot.joints[name];
        robot.links[j.parent].children.push(name);
        robot.links[j.child].parent=name;
    });
    // Static zero-pose transforms for the optional stencil preview adapter.
    // Rotate URDF Z-up into the legacy viewer's Y-up world once, at the root.
    var base=new THREE.Matrix4().makeRotationX(-Math.PI/2);
    function rows(m) { var a=m.elements; return [[a[0],a[4],a[8],a[12]],[a[1],a[5],a[9],a[13]],[a[2],a[6],a[10],a[14]],[a[3],a[7],a[11],a[15]]]; }
    function visit(link, world) {
        robot.links[link].xform=rows(world);
        robot.links[link].children.forEach(function (name) {
            var joint=robot.joints[name];
            var child=new THREE.Matrix4().multiplyMatrices(world,originMatrix(joint.origin));
            joint.xform=rows(child); visit(joint.child,child);
        });
    }
    visit(robot.base,base);
}());
