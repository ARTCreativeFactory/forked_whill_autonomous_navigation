"""Serialize producer diagnostics without interpreting robot health or safety."""


def diagnostic_rows(msg):
    return [{'name': str(row.name), 'level': int(row.level),
             'message': str(row.message), 'hardware_id': str(row.hardware_id),
             'values': {str(item.key): str(item.value) for item in row.values}}
            for row in msg.status]
